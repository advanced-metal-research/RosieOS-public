package denseexec

import (
	"context"
	"time"

	"rosieos/rt-core/ipcclient"
	"rosieos/rt-core/sdk/control"
)

type gripTelemetry interface {
	TelemetryPeek(context.Context, uint64) (ipcclient.TelemetryBatchHeaderV1, *ipcclient.CycleCaptureRecordV2, error)
	TelemetryStream(context.Context, uint64, func(control.TelemetryBatch) error) error
}

type gripMonitor struct {
	lane         jointJogLane
	endConfirmed bool
	endSeq       uint64
	gripReadings
	adapter, daemon string
	ready           bool
	readyCh         chan struct{}
	primeSequence   uint64
	cancel          context.CancelFunc
	watchdog        *time.Timer
}

// Start behind the preparation fence. No closing input can be published until
// the stream has delivered a valid record from the open native generation.
func (r *RTCoreController) startGripLocked(h *jointJogHold) <-chan struct{} {
	axis := r.description.Axes[gripAxis]
	g := &gripMonitor{lane: h.lane, adapter: r.adapter, daemon: r.daemon, readyCh: make(chan struct{})}
	g.grant, g.config, g.home = r.fence.Generation, r.observation.Generations.ConfigurationEpoch, r.observation.Generations.HomeEpoch
	g.radPerCount = float64(axis.Sign) / axis.CountsPerUnit
	g.report = GripReport{TargetID: h.intent.TargetID, SessionID: h.intent.SessionID, Revision: h.intent.Revision, Generation: h.lane.Generation(), Settings: *h.intent.TorqueStop, State: "active"}
	ctx, cancel := context.WithCancel(context.Background())
	g.cancel = cancel
	g.watchdog = time.AfterFunc(h.lifetime, cancel)
	r.lastGrip, h.grip = g, g
	go r.readGrip(ctx, h, r.c.(gripTelemetry), r.observation.Motion.TimeNS, r.telemetryAnchor)
	return g.readyCh
}

func (g *gripMonitor) validHeader(header ipcclient.TelemetryBatchHeaderV1) bool {
	return header.CyclePeriodNs == 1_000_000 && header.AxisCount > gripAxis &&
		incarnationString(header.AdapterIncarnation) == g.adapter && incarnationString(header.DaemonIncarnation) == g.daemon
}

func (r *RTCoreController) readGrip(ctx context.Context, h *jointJogHold, reader gripTelemetry, nativeNS uint64, anchor *telemetryAnchor) {
	g := h.grip
	// As for TelemetryWindow, anchor a near-head cursor on the daemon's clock.
	// Admission still needs the first matching jog record; an estimate grants nothing.
	if anchor == nil || anchor.daemon != g.daemon || anchor.periodNS != 1_000_000 {
		header, first, err := reader.TelemetryPeek(ctx, 0)
		anchor = nil
		if err == nil && first != nil && g.validHeader(header) {
			anchor = &telemetryAnchor{daemon: g.daemon, sequence: first.Seq, timeNS: first.TNs, periodNS: header.CyclePeriodNs}
		}
	}
	if anchor != nil {
		after := anchor.sequence - 1
		if nativeNS > anchor.timeNS {
			after += (nativeNS - anchor.timeNS) / anchor.periodNS
		}
		_ = reader.TelemetryStream(ctx, after, func(b control.TelemetryBatch) error {
			if !g.validHeader(b.Header) {
				return context.Canceled
			}
			for i := range b.Records {
				if ctx.Err() != nil || !r.gripRecord(h, &b.Records[i]) {
					return context.Canceled
				}
			}
			return nil
		})
	}
	r.mu.Lock()
	g.watchdog.Stop()
	g.cancel()
	if r.jog == h {
		_ = r.finishJointJogLocked(h, rtRefused(JogEndIncompleteTelemetry))
		return
	}
	if g.report.State == "stopping" {
		g.report.State = "incomplete"
	}
	r.mu.Unlock()
}

func (g *gripMonitor) completeIfSettled() {
	if g.report.Standstill != nil && g.endConfirmed {
		g.report.State = "complete"
		if g.report.Trigger != nil && (g.report.Trigger.PositionRad == nil || g.report.Onset.PositionRad == nil) {
			g.report.State = "incomplete"
		}
		g.cancel()
	}
}

func (r *RTCoreController) retireGripLocked(h *jointJogHold, reason string) {
	g := h.grip
	switch reason {
	case "":
		reason = "client_end"
	case "joint_limit", "outside_limits_outward":
		reason = "travel_limit"
	}
	if r.lastJogEnd != nil && r.lastJogEnd.Code == JogEndDriveFault {
		reason = "drive_fault"
	}
	g.report.EndReason, g.endSeq = reason, r.jogEndSeq
	switch reason {
	case JogEndTorqueReached, "client_end", "travel_limit":
		g.report.State = "stopping"
		bound, _ := r.jogStopBoundLocked(h)
		g.watchdog.Reset(r.timingLocked().CallBudget + bound + h.lifetime)
	default:
		g.report.State = "incomplete"
		g.watchdog.Stop()
		g.cancel()
	}
}

func (r *RTCoreController) gripRecord(h *jointJogHold, v *ipcclient.CycleCaptureRecordV2) bool {
	r.mu.Lock()
	g := h.grip
	active := r.jog == h
	if !active && g.report.State != "stopping" {
		r.mu.Unlock()
		return false
	}
	if !g.matches(v) {
		// The cursor can start before the Begin. After admission, a changed fence
		// ends observation; it can never acquire the generation that replaced it.
		r.mu.Unlock()
		return !g.ready
	}
	a := &v.Ax[gripAxis]
	if gripDriveFault(v) {
		if active {
			_ = r.finishJointJogLocked(h, rtRefused("drive_fault"))
		} else {
			g.report.State, g.report.EndReason = "incomplete", "drive_fault"
			r.mu.Unlock()
		}
		return false
	}
	if v.Armed == 0 || v.GrantActive == 0 || v.SafetyFaultMask != 0 || v.ExecutionFaultReasons != 0 {
		r.mu.Unlock()
		return false
	}
	valid := a.PdoFresh != 0 && a.TorqueValid != 0
	if !active {
		if g.settled(v) {
			g.completeIfSettled()
		}
		r.mu.Unlock()
		return true
	}
	if v.JogAxisMask != 1<<gripAxis || v.JogSessionOpen == 0 {
		r.mu.Unlock()
		return false
	}
	// A stream can stay connected while returning empty batches, stale data or
	// invalid PDOs. Only a fresh valid sample renews its observation deadline.
	if s := r.observation; s != nil && s.Motion.TimeNS > v.TNs && s.Motion.TimeNS-v.TNs > uint64(h.lifetime) {
		r.mu.Unlock()
		return false
	}
	if valid {
		g.watchdog.Reset(h.lifetime)
		if !g.ready {
			r.telemetryAnchor = &telemetryAnchor{daemon: g.daemon, sequence: v.Seq, timeNS: v.TNs, periodNS: 1_000_000}
			g.primeSequence, g.ready = v.JogSourceSequence, true
			close(g.readyCh)
		}
	}
	if h.sentOrigin != 0 && v.JogHasInput != 0 && v.JogSourceSequence > g.primeSequence && g.closing(v) {
		_ = r.finishJointJogLocked(h, rtRefused(JogEndTorqueReached))
		return true // consume the native stop and standstill on this stream
	}
	r.mu.Unlock()
	return true
}
