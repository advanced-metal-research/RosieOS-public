package denseexec

import (
	"context"
	"encoding/json"
	"io"
	"testing"
	"time"

	"rosieos/rt-core/ipcclient"
	"rosieos/rt-core/sdk/control"
)

type gripTestClient struct {
	*fakeRTCore
	frames chan []ipcclient.CycleCaptureRecordV2
}

func gripHeader() ipcclient.TelemetryBatchHeaderV1 {
	h := ipcclient.TelemetryBatchHeaderV1{CyclePeriodNs: 1_000_000, AxisCount: 7}
	copy(h.AdapterIncarnation[:], "adapter")
	copy(h.DaemonIncarnation[:], "daemon")
	return h
}

func (f *gripTestClient) TelemetryPeek(context.Context, uint64) (ipcclient.TelemetryBatchHeaderV1, *ipcclient.CycleCaptureRecordV2, error) {
	v := gripCycle(1, 0)
	return gripHeader(), &v, nil
}
func (f *gripTestClient) TelemetryStream(ctx context.Context, after uint64, cb func(control.TelemetryBatch) error) error {
	for {
		select {
		case <-ctx.Done():
			return ctx.Err()
		case records, ok := <-f.frames:
			if !ok {
				return io.EOF
			}
			if err := cb(control.TelemetryBatch{Header: gripHeader(), Records: records}); err != nil {
				return err
			}
		}
	}
}

func gripFixture(t *testing.T) (*RTCoreController, *gripTestClient, JointJogIntent) {
	t.Helper()
	r, f, _ := rtFake(t)
	c := &gripTestClient{f, make(chan []ipcclient.CycleCaptureRecordV2, 8)}
	r.c = c
	a := &f.description.Axes[6]
	a.CountsPerUnit, a.Sign, a.MaxVelocity = 100, 1, 2
	if _, err := r.Arm(context.Background(), true); err != nil {
		t.Fatal(err)
	}
	r.jogOpen = func(_ context.Context, mask uint32, _ uint64) (jointJogLane, error) {
		if mask != 64 {
			t.Fatalf("opened mask %d", mask)
		}
		return &fakeJointLane{f: f}, nil
	}
	in := JointJogIntent{TargetID: "bench", SessionID: r.Status(context.Background()).Session.ID, Axis: 6, Direction: -1, Fraction: 0.1, TorqueStop: &GripTorqueStop{300, 2}}
	// An older generation can appear in the first batch before our lane.
	old, ready := gripCycle(1, 900), gripCycle(2, 0)
	old.JogGeneration--
	ready.JogHasInput, ready.JogSourceSequence = 0, 0
	c.frames <- []ipcclient.CycleCaptureRecordV2{old, ready}
	return r, c, in
}

func TestGripJogReports(t *testing.T) {
	for _, reason := range []string{"client_end", "travel_limit", "torque_reached", "incomplete_telemetry", "drive_fault"} {
		t.Run(reason, func(t *testing.T) {
			r, c, in := gripFixture(t)
			ctx := context.Background()
			state, err := r.JointJog(ctx, "begin", in)
			if err != nil || !state.Active || !state.TorqueStopSupported || state.Generation != 17 {
				t.Fatalf("%+v %v", state, err)
			}
			in.TorqueStop = nil
			if _, err = r.JointJog(ctx, "update", in); err != nil {
				t.Fatal(err)
			}
			c.frames <- []ipcclient.CycleCaptureRecordV2{gripCycle(3, 120), gripCycle(4, -600)}
			rtAwait(t, func() bool { return r.JointJogState().GripReport.BaselineSamples == 2 })
			switch reason {
			case "client_end":
				if _, err = r.JointJog(ctx, "end", in); err != nil {
					t.Fatal(err)
				}
			case "travel_limit":
				r.mu.Lock()
				s := *r.observation
				s.Jog = &ipcclient.JogObservation{JogGeneration: 17, AppGrantGeneration: 1, StateReason: ipcclient.JogReasonLimited, Open: 1, HasInput: 1}
				r.observation = &s
				r.mu.Unlock()
				r.observeJointJog()
			case "torque_reached":
				c.frames <- []ipcclient.CycleCaptureRecordV2{gripCycle(5, 300), gripCycle(6, 345)}
			case "incomplete_telemetry":
				close(c.frames)
			case "drive_fault":
				v := gripCycle(5, 500)
				v.Ax[6].Statusword = 8
				c.frames <- []ipcclient.CycleCaptureRecordV2{v}
			}
			rtAwait(t, func() bool { return !r.JointJogState().Active })
			report := r.JointJogState().GripReport
			if report.EndReason != reason || report.Revision != in.Revision || report.SessionID != in.SessionID || report.Generation != 17 {
				t.Fatalf("%+v", report)
			}
			if reason == "incomplete_telemetry" || reason == "drive_fault" {
				if report.State != "incomplete" || report.Standstill != nil {
					t.Fatal(report)
				}
				return
			}
			if reason == "torque_reached" {
				if report.Trigger == nil || report.Onset.Sequence != 5 || report.Trigger.Sequence != 6 || report.Trigger.TorquePermille != 345 {
					t.Fatal(report)
				}
			} else if report.Trigger != nil {
				t.Fatal(report)
			}
			c.frames <- []ipcclient.CycleCaptureRecordV2{restCycle(7), restCycle(8)}
			rtAwait(t, func() bool { return r.JointJogState().GripReport.State == "complete" })
			s := r.JointJogState().GripReport.Standstill
			if s.Sequence != 8 || *s.PositionRad != 0.4 || s.TorquePermille != 137 {
				t.Fatal(s)
			}
		})
	}
}

// Let the 1 ms reader win the race against Status. Its cleanup must preserve
// the cause in both the identity-bound grip report and the operator's last End.
func TestGripReaderRetainsNativeEnd(t *testing.T) {
	for _, tc := range nativeGripEnds {
		t.Run(tc.name, func(t *testing.T) {
			r, c, in := gripFixture(t)
			begin, err := r.JointJog(context.Background(), "begin", in)
			if err != nil {
				t.Fatal(err)
			}
			v := gripCycle(3, 400)
			tc.change(&v)
			c.frames <- []ipcclient.CycleCaptureRecordV2{v}
			rtAwait(t, func() bool { return !r.JointJogState().Active })
			s := r.JointJogState()
			if g := s.GripReport; g.State != "incomplete" || g.EndReason != tc.reason || g.Generation != begin.Generation || g.Trigger != nil {
				t.Fatalf("grip report %+v", g)
			}
			if s.LastEnd == nil || s.LastEnd.Cause != tc.reason || s.LastEnd.Code == JogEndIncompleteTelemetry {
				t.Fatalf("last End %+v", s.LastEnd)
			}
		})
	}
}

func TestGripNativeCloseDuringPreparation(t *testing.T) {
	r, c, in := gripFixture(t)
	<-c.frames // Replace the initial open-lane record before starting the reader.
	c.frames <- []ipcclient.CycleCaptureRecordV2{restCycle(2)}
	state, err := r.JointJog(context.Background(), "begin", in)
	jointCode(t, err, "jog_closed")
	if state.Active || state.GripReport == nil || state.GripReport.EndReason != "jog_closed" || state.GripReport.State != "incomplete" {
		t.Fatalf("closed before admission: %+v", state)
	}
}

func TestGripPreviousReaderCannotEndNextJog(t *testing.T) {
	r, c, in := gripFixture(t)
	ctx := context.Background()
	if _, err := r.JointJog(ctx, "begin", in); err != nil {
		t.Fatal(err)
	}
	r.mu.Lock()
	old := r.jog
	r.mu.Unlock()
	in.TorqueStop = nil
	if _, err := r.JointJog(ctx, "end", in); err != nil {
		t.Fatal(err)
	}
	c.mu.Lock()
	c.status.Motion.Done = true
	c.mu.Unlock()
	in.Revision = r.JointJogState().Revision
	if _, err := r.JointJog(ctx, "begin", in); err != nil {
		t.Fatal(err)
	}
	// Inject the old callback after replacement, even with the same fake native
	// generation. It cannot retire or publish evidence for the new hold.
	v := gripCycle(30, 650)
	v.Ax[6].Statusword = 8
	r.gripRecord(old, &v)
	if err := r.finishJointJog(old, rtRefused("incomplete_telemetry")); err == nil {
		t.Fatal("lost stream result")
	}
	if s := r.JointJogState(); !s.Active || s.Revision != in.Revision {
		t.Fatal(s)
	}
	if _, err := r.JointJog(ctx, "end", in); err != nil {
		t.Fatal(err)
	}
}

func TestGripRequestValidation(t *testing.T) {
	r, _, in := gripFixture(t)
	for _, change := range []func(*JointJogIntent){
		func(i *JointJogIntent) { i.Axis = 5 }, func(i *JointJogIntent) { i.Direction = 1 },
		func(i *JointJogIntent) { i.TorqueStop = &GripTorqueStop{-300, 20} }, func(i *JointJogIntent) { i.TorqueStop = &GripTorqueStop{300, 0} },
		func(i *JointJogIntent) { i.cartesian = &CartesianJogIntent{} }, func(i *JointJogIntent) { i.trace = &TraceIntent{} },
	} {
		bad := in
		change(&bad)
		_, err := r.JointJog(context.Background(), "begin", bad)
		jointCode(t, err, "grip_settings_invalid")
	}
	for _, wire := range []string{
		`{"torque_stop":null}`,
		`{"axis":6,"axes":[5,6],"torque_stop":{"threshold_permille":300,"consecutive_samples":20}}`,
		`{"torque_stop":{"threshold_permille":300,"consecutive_samples":20,"other":1}}`,
		`{"torque_stop":{"threshold_permille":32768,"consecutive_samples":20}}`,
	} {
		var request JointJogIntent
		if err := json.Unmarshal([]byte(wire), &request); err == nil {
			t.Fatal(wire)
		}
	}
	if r.JointJogState().Active {
		t.Fatal("invalid request opened lane")
	}
}

// Exercise the production SDK reader, the jog lane and native closed/ramping
// telemetry together. The shared fixture starts local simulator processes on
// the Rosie 1400 machine, whose simulated A6-EC drives publish the torque,
// measured velocity and homed coordinate the grip requires. Home is bounded
// like the other composed Home tests, with the simulated browser heartbeat
// holding the session through it.
func TestGripFreeAirComposed(t *testing.T) {
	c, _, _, _, cfg := rtComposedMachineFixture(t, false, "config/machines/simulation/simulation-rosie1400.json", nil)
	r, err := NewRTCore(cfg, Config{ControllerID: "offline-programming:grip-test"}, c)
	if err != nil {
		t.Fatal(err)
	}
	ctx, cancel := context.WithTimeout(context.Background(), 120*time.Second)
	defer cancel()
	defer r.Close(context.Background())
	heartbeat := make(chan struct{})
	defer func() { <-heartbeat }()
	defer cancel()
	go func() {
		defer close(heartbeat)
		// Unverified simulated browser cadence: 100 ms, as in the composed suite.
		ticker := time.NewTicker(100 * time.Millisecond)
		defer ticker.Stop()
		for {
			select {
			case <-ctx.Done():
				return
			case <-ticker.C:
				if session := r.Status(ctx).Session; session != nil {
					_, _ = r.Heartbeat(session.ID)
				}
			}
		}
	}()
	if err := r.Home(ctx); err != nil {
		t.Fatalf("simulated Home: %v", err)
	}
	// Arm needs every coordinate trusted after Home.
	for trusted := false; !trusted; time.Sleep(10 * time.Millisecond) {
		if ctx.Err() != nil {
			t.Fatal("axes not trusted after Home")
		}
		s, err := c.Status(ctx)
		trusted = err == nil && s.Core.SafetyFaultMask == 0
		for _, a := range s.Axes {
			trusted = trusted && a.PositionState == "trusted" && a.Readiness != "faulted"
		}
	}
	if _, err := r.Arm(ctx, true); err != nil {
		t.Fatal(err)
	}
	before, err := c.Status(ctx)
	if err != nil {
		t.Fatal(err)
	}
	in := JointJogIntent{TargetID: "bench", SessionID: r.Status(ctx).Session.ID, Axis: 6, Direction: -1, Fraction: 0.03, TorqueStop: &GripTorqueStop{32767, 20}}
	state, err := r.JointJog(ctx, "begin", in)
	if err != nil || !state.Active || state.GripReport == nil {
		t.Fatalf("begin %+v %v", state, err)
	}
	in.TorqueStop = nil
	tick := time.NewTicker(jointJogCadence)
	defer tick.Stop()
	for {
		select {
		case <-ctx.Done():
			t.Fatal(ctx.Err())
		case <-tick.C:
		}
		if _, err := r.JointJog(ctx, "update", in); err != nil {
			t.Fatal(err)
		}
		s, err := c.Status(ctx)
		if err != nil {
			t.Fatal(err)
		}
		if s.Axes[6].LogicalPosition < before.Axes[6].LogicalPosition-0.001 {
			break
		}
	}
	if _, err := r.JointJog(ctx, "end", in); err != nil {
		t.Fatal(err)
	}
	rtAwait(t, func() bool {
		_, _ = r.Heartbeat(in.SessionID)
		report := r.JointJogState().GripReport
		if report.State == "incomplete" {
			t.Fatalf("incomplete simulator grip: %+v", report)
		}
		return report.State == "complete"
	})
	report := r.JointJogState().GripReport
	if report.EndReason != "client_end" || report.Generation != state.Generation || report.Trigger != nil || report.Standstill.PositionRad == nil {
		t.Fatal(report)
	}
}
