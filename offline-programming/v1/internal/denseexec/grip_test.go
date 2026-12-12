package denseexec

import (
	"testing"

	"rosieos/rt-core/ipcclient"
)

func gripCycle(seq uint64, tq int16) ipcclient.CycleCaptureRecordV2 {
	v := ipcclient.CycleCaptureRecordV2{Seq: seq, TNs: seq * 1_000_000, Axes: 7, JogGeneration: 17, AppGrantGeneration: 1, JogAxisMask: 64, JogSessionOpen: 1, JogHasInput: 1, JogSourceSequence: 1, Armed: 1, GrantActive: 1, HomeValidMask: 64}
	v.Ax[6] = ipcclient.CycleCaptureAxisV2{TorqueRaw: tq, TorqueValid: 1, PdoFresh: 1, CoordinateValid: 1, CoordinateSourceValid: 1, CoordinateCounts: 1050, NativeHomePositionOffset: -1000, VelocityActualValid: 1, VelocityActualCountsPerS: -7}
	return v
}

func TestGripSignedConsecutiveCycles(t *testing.T) {
	g := gripReadings{radPerCount: 0.01, report: GripReport{Settings: GripTorqueStop{300, 20}}}
	// Empty travel with a large opposite-signed spike, followed by broken
	// crossing streaks (gap, invalid torque, stale PDO and a subthreshold cycle).
	for seq := uint64(1); seq <= 118; seq++ {
		v := gripCycle(seq, 310)
		switch {
		case seq <= 18:
			v.Ax[6].TorqueRaw = 120
		case seq == 19:
			v.Ax[6].TorqueRaw = -900
		case seq == 39:
			continue
		case seq == 59:
			v.Ax[6].TorqueValid = 0
		case seq == 79:
			v.Ax[6].PdoFresh = 0
		case seq == 98:
			v.Ax[6].TorqueRaw = 299
		case seq >= 99:
			v.Ax[6].TorqueRaw = 300
		}
		if got := g.closing(&v); got != (seq == 118) {
			t.Fatalf("seq %d trip %v", seq, got)
		}
		if seq == 50 && g.closing(&v) {
			t.Fatal("duplicate tripped")
		}
	}
	r := g.report
	if r.Onset.Sequence != 99 || r.Trigger.Sequence != 118 || r.Trigger.TorquePermille != 300 || *r.Trigger.PositionRad != 0.5 || r.InvalidSamples != 2 || r.MissingSamples != 1 || r.BaselineSamples != 19 {
		t.Fatalf("%+v", r)
	}
}

func TestGripOneSampleAndUnavailablePosition(t *testing.T) {
	g := gripReadings{radPerCount: -0.01, report: GripReport{Settings: GripTorqueStop{1, 1}}}
	v := gripCycle(25, 2)
	v.HomeValidMask = 0
	if !g.closing(&v) || g.report.Trigger.PositionRad != nil || g.report.Onset.Sequence != 25 {
		t.Fatal(g.report)
	}
}

func TestGripSettings(t *testing.T) {
	for _, s := range []GripTorqueStop{{}, {-300, 20}, {0, 20}, {300, 0}} {
		if s.valid() {
			t.Fatal(s)
		}
	}
	if !(GripTorqueStop{275, 7}).valid() {
		t.Fatal("request-supplied settings rejected")
	}
}

func restCycle(seq uint64) ipcclient.CycleCaptureRecordV2 {
	v := gripCycle(seq, 137)
	v.JogSessionOpen, v.JogAxisMask, v.JogHasInput = 0, 0, 0
	v.MotionDone = 1
	v.Ax[6].VelocityActualCountsPerS = 0
	v.Ax[6].CoordinateCounts = 1040
	return v
}

func TestGripStandstillRequiresNativeClosureAndMeasurement(t *testing.T) {
	g := gripReadings{radPerCount: 0.01}
	for seq := uint64(1); seq <= 10; seq++ {
		v := restCycle(seq)
		switch seq {
		case 2:
			v.JogRamping = 1
		case 3:
			v.JogSessionOpen = 1
		case 4:
			v.MotionDone = 0
		case 5:
			v.Ax[6].TorqueValid = 0
		case 6:
			v.Ax[6].PdoFresh = 0
		case 7:
			v.Ax[6].VelocityActualValid = 0
		case 8:
			v.Ax[6].CoordinateCounts++
		}
		if got := g.settled(&v); got != (seq == 10) {
			t.Fatalf("standstill at %d: %v", seq, got)
		}
	}
	s := g.report.Standstill
	if s.Sequence != 10 || *s.PositionRad != 0.4 || s.TorquePermille != 137 {
		t.Fatal(s)
	}
}
func TestGripCycleOwnershipAndDriveFault(t *testing.T) {
	g := gripReadings{grant: 1, config: 3, home: 4, report: GripReport{Generation: 17}}
	v := gripCycle(1, 500)
	v.ConfigurationEpoch, v.HomeEpoch = 3, 4
	if !g.matches(&v) || gripDriveFault(&v) {
		t.Fatal("valid cycle")
	}
	for _, change := range []func(*ipcclient.CycleCaptureRecordV2){
		func(v *ipcclient.CycleCaptureRecordV2) { v.JogGeneration++ }, func(v *ipcclient.CycleCaptureRecordV2) { v.AppGrantGeneration++ },
		func(v *ipcclient.CycleCaptureRecordV2) { v.ConfigurationEpoch++ }, func(v *ipcclient.CycleCaptureRecordV2) { v.HomeEpoch++ }, func(v *ipcclient.CycleCaptureRecordV2) { v.Axes = 6 },
	} {
		other := v
		change(&other)
		if g.matches(&other) {
			t.Fatal("foreign cycle accepted")
		}
	}
	v.Ax[6].Statusword = 8
	if !gripDriveFault(&v) {
		t.Fatal("missed drive fault")
	}
	v.Ax[6].PdoFresh = 0
	if gripDriveFault(&v) {
		t.Fatal("stale drive status")
	}
}

var nativeGripEnds = []struct {
	name, reason string
	change       func(*ipcclient.CycleCaptureRecordV2)
}{
	{"disarmed", "jog_not_ready", func(v *ipcclient.CycleCaptureRecordV2) { v.Armed = 0 }},
	{"safety fault and disarm", "rt_core_fault", func(v *ipcclient.CycleCaptureRecordV2) { v.SafetyFaultMask, v.Armed = 1, 0 }},
	{"execution fault", "rt_core_fault", func(v *ipcclient.CycleCaptureRecordV2) { v.ExecutionFaultReasons = 1 }},
	{"inactive grant", "jog_authority_lost", func(v *ipcclient.CycleCaptureRecordV2) { v.GrantActive = 0 }},
	{"released grant", "jog_authority_lost", func(v *ipcclient.CycleCaptureRecordV2) { v.AppGrantGeneration, v.GrantActive = 0, 0 }},
	{"closed lane", "jog_closed", func(v *ipcclient.CycleCaptureRecordV2) { v.JogSessionOpen, v.JogAxisMask = 0, 0 }},
	{"changed mask", "jog_wrong_identity", func(v *ipcclient.CycleCaptureRecordV2) { v.JogAxisMask = 1 }},
	{"replacement lane with fault", "jog_wrong_identity", func(v *ipcclient.CycleCaptureRecordV2) { v.JogGeneration++; v.Ax[6].Statusword = 8 }},
}

func TestGripNativeEndReason(t *testing.T) {
	g := gripReadings{grant: 1, report: GripReport{Generation: 17}}
	for _, tc := range nativeGripEnds {
		t.Run(tc.name, func(t *testing.T) {
			v := gripCycle(3, 400)
			tc.change(&v)
			if got := g.nativeEndReason(&v, true); got != tc.reason {
				t.Fatalf("got %q, want %q", got, tc.reason)
			}
		})
	}
	v := restCycle(4)
	if reason := g.nativeEndReason(&v, false); reason != "" {
		t.Fatalf("expected closure while waiting for standstill: %q", reason)
	}
}
