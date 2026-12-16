package robotdesc

import (
	"reflect"
	"testing"
	"time"
)

// chainJoints runs ChainJoints with a deadline: a cycle that is not caught
// loops forever, and a hung test names nothing.
func chainJoints(t *testing.T, u URDF, base, link string) []string {
	t.Helper()
	done := make(chan []string, 1)
	go func() { done <- u.ChainJoints(base, link) }()
	select {
	case got := <-done:
		return got
	case <-time.After(2 * time.Second):
		t.Fatalf("ChainJoints(%q, %q) did not terminate", base, link)
		return nil
	}
}

func TestChainJointsFixedJointCycleTerminates(t *testing.T) {
	// a -> b -> a through fixed joints only: the walk never reaches "base"
	// and never appends a revolute joint, so only a step count can stop it.
	u := URDF{Joints: map[string]URDFJoint{
		"ab": {Type: "fixed", Parent: "a", Child: "b"},
		"ba": {Type: "fixed", Parent: "b", Child: "a"},
	}}
	if got := chainJoints(t, u, "base", "a"); got != nil {
		t.Fatalf("ChainJoints on a fixed-joint cycle = %v, want nil", got)
	}
}

func TestChainJointsKeepsRevoluteJointsOfAMixedChain(t *testing.T) {
	u := URDF{Joints: map[string]URDFJoint{
		"mount":  {Type: "fixed", Parent: "base", Child: "a"},
		"j1":     {Type: "revolute", Parent: "a", Child: "b"},
		"flange": {Type: "fixed", Parent: "b", Child: "c"},
		"j2":     {Type: "revolute", Parent: "c", Child: "tip"},
	}}
	want := []string{"j1", "j2"}
	if got := chainJoints(t, u, "base", "tip"); !reflect.DeepEqual(got, want) {
		t.Fatalf("ChainJoints = %v, want %v", got, want)
	}
}

func TestChainJointsAcceptsAChainUsingEveryJoint(t *testing.T) {
	// The boundary: the walk takes exactly len(Joints) steps and must not
	// be refused as a cycle.
	u := URDF{Joints: map[string]URDFJoint{
		"j1": {Type: "revolute", Parent: "base", Child: "mid"},
		"j2": {Type: "fixed", Parent: "mid", Child: "tip"},
	}}
	want := []string{"j1"}
	if got := chainJoints(t, u, "base", "tip"); !reflect.DeepEqual(got, want) {
		t.Fatalf("ChainJoints = %v, want %v", got, want)
	}
	u.Joints["j2"] = URDFJoint{Type: "revolute", Parent: "mid", Child: "tip"}
	want = []string{"j1", "j2"}
	if got := chainJoints(t, u, "base", "tip"); !reflect.DeepEqual(got, want) {
		t.Fatalf("ChainJoints = %v, want %v", got, want)
	}
}

func TestChainJointsEmptyForUnnamedOrDisconnected(t *testing.T) {
	u := URDF{Joints: map[string]URDFJoint{
		"j1": {Type: "revolute", Parent: "base", Child: "tip"},
	}}
	if got := chainJoints(t, u, "", "tip"); got != nil {
		t.Fatalf("unnamed base = %v, want nil", got)
	}
	if got := chainJoints(t, u, "base", "elsewhere"); got != nil {
		t.Fatalf("disconnected = %v, want nil", got)
	}
}
