package denseexec

import "rosieos/rt-core/ipcclient"

const gripAxis = 6

// Positive raw drive torque loads the jaws on this gripper's negative J7 jog.
type GripTorqueStop struct {
	ThresholdPermille  int16  `json:"threshold_permille"`
	ConsecutiveSamples uint16 `json:"consecutive_samples"`
}

func (s GripTorqueStop) valid() bool {
	return s.ThresholdPermille > 0 && s.ConsecutiveSamples > 0
}

type GripSample struct {
	Sequence       uint64   `json:"sequence"`
	TorquePermille int16    `json:"torque_permille"`
	PositionRad    *float64 `json:"position_rad"`
}

type GripReport struct {
	TargetID             string         `json:"target_id"`
	SessionID            string         `json:"session_id"`
	Revision             uint64         `json:"revision"`
	Generation           uint64         `json:"generation"`
	Settings             GripTorqueStop `json:"torque_stop"`
	State                string         `json:"state"`
	EndReason            string         `json:"end_reason,omitempty"`
	MissingSamples       uint64         `json:"missing_samples"`
	InvalidSamples       uint64         `json:"invalid_samples"`
	BaselineSamples      uint64         `json:"baseline_samples"`
	BaselineMeanPermille float64        `json:"baseline_mean_permille"`
	Onset                *GripSample    `json:"onset,omitempty"`
	Trigger              *GripSample    `json:"trigger,omitempty"`
	Standstill           *GripSample    `json:"standstill,omitempty"`
}

type gripReadings struct {
	grant, config, home uint64
	restSeq             uint64
	restCounts          int64
	report              GripReport
	radPerCount         float64
	previous            uint64
	streak              uint16
	first               GripSample
	crossed             bool
}

func (g *gripReadings) sample(v *ipcclient.CycleCaptureRecordV2) GripSample {
	a := &v.Ax[gripAxis]
	s := GripSample{Sequence: v.Seq, TorquePermille: a.TorqueRaw}
	if v.HomeValidMask&(1<<gripAxis) != 0 && a.PdoFresh != 0 && a.CoordinateValid != 0 && a.CoordinateSourceValid != 0 {
		pos := (float64(a.CoordinateCounts) + float64(a.NativeHomePositionOffset)) * g.radPerCount
		s.PositionRad = &pos
	}
	return s
}

// closing consumes only records from the admitted nonzero input of this jog.
// The baseline summarizes moving, below-threshold samples before the first
// crossing. Onset is the first sample of the streak that actually triggered.
func (g *gripReadings) closing(v *ipcclient.CycleCaptureRecordV2) bool {
	if v.Seq <= g.previous {
		return false
	}
	if g.previous != 0 && v.Seq != g.previous+1 {
		g.report.MissingSamples += v.Seq - g.previous - 1
		g.streak = 0
	}
	g.previous = v.Seq
	a := &v.Ax[gripAxis]
	if a.TorqueValid == 0 || a.PdoFresh == 0 {
		g.report.InvalidSamples++
		g.streak = 0
		return false
	}
	if a.TorqueRaw < g.report.Settings.ThresholdPermille {
		g.streak = 0
		if !g.crossed && a.VelocityActualValid != 0 && float64(a.VelocityActualCountsPerS)*g.radPerCount < 0 {
			g.report.BaselineSamples++
			g.report.BaselineMeanPermille += (float64(a.TorqueRaw) - g.report.BaselineMeanPermille) / float64(g.report.BaselineSamples)
		}
		return false
	}
	g.crossed = true
	if g.streak == 0 {
		g.first = g.sample(v)
	}
	g.streak++
	if g.streak != g.report.Settings.ConsecutiveSamples {
		return false
	}
	first, last := g.first, g.sample(v)
	g.report.Onset, g.report.Trigger = &first, &last
	return true
}

func gripDriveFault(v *ipcclient.CycleCaptureRecordV2) bool {
	for i := range min(int(v.Axes), len(v.Ax)) {
		a := &v.Ax[i]
		if a.PdoFresh != 0 && a.Statusword&8 != 0 {
			return true
		}
	}
	return false
}

func (g *gripReadings) matches(v *ipcclient.CycleCaptureRecordV2) bool {
	return v.Axes > gripAxis && v.JogGeneration == g.report.Generation && v.AppGrantGeneration == g.grant &&
		v.ConfigurationEpoch == g.config && v.HomeEpoch == g.home
}

// Capture records carry lane state, but no native close-reason code. Attribute
// only what this cycle establishes, before releasing the hold to the End path.
func (g *gripReadings) nativeEndReason(v *ipcclient.CycleCaptureRecordV2, active bool) string {
	switch {
	case v.Axes <= gripAxis:
		return "incomplete_telemetry"
	case v.AppGrantGeneration != g.grant:
		return "jog_authority_lost"
	case !g.matches(v):
		return "jog_wrong_identity"
	case gripDriveFault(v):
		return "drive_fault"
	case v.SafetyFaultMask != 0 || v.ExecutionFaultReasons != 0:
		return "rt_core_fault"
	case v.GrantActive == 0:
		return "jog_authority_lost"
	case v.Armed == 0:
		return "jog_not_ready"
	case active && v.JogSessionOpen == 0:
		return "jog_closed"
	case active && v.JogAxisMask != 1<<gripAxis:
		return "jog_wrong_identity"
	default:
		return ""
	}
}

// Two adjacent samples must show the same achieved coordinate after native
// closure and ramp completion, with measured zero velocity and valid torque.
func (g *gripReadings) settled(v *ipcclient.CycleCaptureRecordV2) bool {
	a := &v.Ax[gripAxis]
	if a.TorqueValid == 0 || v.JogSessionOpen != 0 || v.JogRamping != 0 || v.MotionDone == 0 ||
		a.VelocityActualValid == 0 || a.VelocityActualCountsPerS != 0 || v.ActiveTrajId != 0 {
		return false
	}
	s := g.sample(v)
	if s.PositionRad == nil {
		return false
	}
	settled := g.restSeq != 0 && v.Seq == g.restSeq+1 && a.CoordinateCounts == g.restCounts
	g.restSeq, g.restCounts = v.Seq, a.CoordinateCounts
	if settled && g.report.Standstill == nil {
		g.report.Standstill = &s
	}
	return settled
}
