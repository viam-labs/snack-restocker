package snackrestocker

import (
	"context"
	"errors"
	"reflect"
	"strings"
	"testing"
)

var fixedPoses = []string{"restock-1-find", "restock-2-reach-snack", "restock-3-lift-snack"}

func fixedOnlyConfig() *PickerConfig {
	return &PickerConfig{Gripper: "gripper", Mode: modeFixed, FixedPickPoses: fixedPoses}
}

func fallbackConfig() *PickerConfig {
	conf := newRobotConfig()
	conf.FixedPickPoses = fixedPoses
	conf.FallbackToFixed = true
	return conf
}

func noBags() map[string]interface{} { return map[string]interface{}{"objects": []interface{}{}} }

func TestFixedOnlyConfigNeedsNoVision(t *testing.T) {
	deps, _, err := fixedOnlyConfig().Validate("picker")
	if err != nil {
		t.Fatal(err)
	}
	want := []string{"rdk:component:gripper/gripper", "rdk:component:switch/restock-1-find",
		"rdk:component:switch/restock-2-reach-snack", "rdk:component:switch/restock-3-lift-snack"}
	if !reflect.DeepEqual(deps, want) {
		t.Fatalf("deps=%v, want %v", deps, want)
	}
}

func TestFixedConfigValidation(t *testing.T) {
	cases := map[string]*PickerConfig{
		"fixed_pick_poses must list 3": {Gripper: "g", Mode: modeFixed},
		"fixed_pick_poses must list 3 pose switches (find, reach, lift), got 2": {
			Gripper: "g", Mode: modeFixed, FixedPickPoses: fixedPoses[:2]},
		"empty name":   {Gripper: "g", Mode: modeFixed, FixedPickPoses: []string{"a", "", "c"}},
		"mode must be": {Gripper: "g", Vision: "v", TCPFrame: "t", Mode: "blind"},
		"vision":       {Gripper: "g", FixedPickPoses: fixedPoses},
		"tcp_frame":    {Gripper: "g", Mode: modeFixed, FixedPickPoses: fixedPoses, Vision: "v"},
	}
	for want, conf := range cases {
		if _, _, err := conf.Validate("picker"); err == nil || !strings.Contains(err.Error(), want) {
			t.Fatalf("%+v: err=%v, want it to mention %q", conf, err, want)
		}
	}
	conf := newRobotConfig()
	conf.FallbackToFixed = true
	if _, _, err := conf.Validate("picker"); err == nil || !strings.Contains(err.Error(), "fixed_pick_poses") {
		t.Fatalf("fallback without poses: err=%v", err)
	}
	// A pose shared with view_pose is listed once.
	conf = fallbackConfig()
	conf.ViewPose = "restock-1-find"
	deps, _, err := conf.Validate("picker")
	if err != nil {
		t.Fatal(err)
	}
	seen := map[string]int{}
	for _, d := range deps {
		seen[d]++
	}
	if seen["rdk:component:switch/restock-1-find"] != 1 {
		t.Fatalf("deps=%v", deps)
	}
}

func TestFixedPickReplaysThePoses(t *testing.T) {
	rig := newStandaloneRig(t, fixedOnlyConfig(), nil)
	resp, err := rig.p.DoCommand(context.Background(), map[string]interface{}{"pick": true})
	if err != nil {
		t.Fatal(err)
	}
	if resp["status"] != "complete" || resp["pick_snack"] != "complete" || resp["mode"] != modeFixed {
		t.Fatalf("pick: %v", resp)
	}
	if resp["fallback"] != nil {
		t.Fatalf("a fixed-mode pick is not a fallback: %v", resp)
	}
	if !reflect.DeepEqual(rig.visited, fixedPoses) {
		t.Fatalf("poses %v, want %v", rig.visited, fixedPoses)
	}
	// Open at the find pose, close at the reach pose.
	if !reflect.DeepEqual(rig.grips, []interface{}{"open", "grab"}) {
		t.Fatalf("gripper: %v", rig.grips)
	}
	status, _ := rig.p.DoCommand(context.Background(), map[string]interface{}{"status": true})
	if got := phases(status); !reflect.DeepEqual(got, []string{"fixed_find", "fixed_reach", "gripping", "lifting", "complete"}) {
		t.Fatalf("phases: %v", got)
	}
}

func TestFixedPickUsesConfiguredGripperCommands(t *testing.T) {
	conf := fixedOnlyConfig()
	conf.GripperOpenCommand = map[string]interface{}{"set": 850.0}
	conf.GripperCloseCommand = map[string]interface{}{"set": 30.0}
	rig := newStandaloneRig(t, conf, nil)
	rig.p.DoCommand(context.Background(), map[string]interface{}{"pick": true})
	want := []interface{}{map[string]interface{}{"set": 850.0}, map[string]interface{}{"set": 30.0}}
	if !reflect.DeepEqual(rig.grips, want) {
		t.Fatalf("gripper: %v", rig.grips)
	}
}

func TestFixedPickDryRunAndHoverOnly(t *testing.T) {
	rig := newStandaloneRig(t, fixedOnlyConfig(), nil)
	resp, _ := rig.p.DoCommand(context.Background(), map[string]interface{}{"pick": true, "dry_run": true})
	if resp["status"] != "planned" || len(rig.visited) != 0 || len(rig.grips) != 0 {
		t.Fatalf("dry run should not move: %v visited=%v grips=%v", resp, rig.visited, rig.grips)
	}
	resp, _ = rig.p.DoCommand(context.Background(), map[string]interface{}{"pick": true, "hover_only": true})
	if resp["status"] != "hovering" || !reflect.DeepEqual(rig.visited, fixedPoses[:1]) ||
		!reflect.DeepEqual(rig.grips, []interface{}{"open"}) {
		t.Fatalf("hover_only: %v visited=%v grips=%v", resp, rig.visited, rig.grips)
	}
}

func TestFallbackWhenVisionFindsNoBag(t *testing.T) {
	rig := newStandaloneRig(t, fallbackConfig(), noBags())
	resp, err := rig.p.DoCommand(context.Background(), map[string]interface{}{"pick": true})
	if err != nil {
		t.Fatal(err)
	}
	if resp["status"] != "complete" || resp["mode"] != modeFixed || resp["fallback"] != true {
		t.Fatalf("should fall back to the fixed pick: %v", resp)
	}
	from := resp["fallback_from"].(map[string]interface{})
	if from["mode"] != modeVision || from["error"] != "no snack bags found" {
		t.Fatalf("fallback_from: %v", from)
	}
	if len(rig.moves) != 0 || !reflect.DeepEqual(rig.visited, fixedPoses) {
		t.Fatalf("moves=%v visited=%v", rig.moves, rig.visited)
	}
	status, _ := rig.p.DoCommand(context.Background(), map[string]interface{}{"status": true})
	got := phases(status)
	if got[0] != "segmenting" || got[1] != "no_target" || got[2] != "fallback_fixed" || got[len(got)-1] != "complete" {
		t.Fatalf("phases: %v", got)
	}
	if status["fallback_reason"] != "no snack bags found" || status["mode"] != modeFixed {
		t.Fatalf("status: %v", status)
	}
}

func TestFallbackWhenNoBagIsReachable(t *testing.T) {
	rig := newStandaloneRig(t, fallbackConfig(), twoBags())
	rig.move = func(ctx context.Context) error { return errors.New("no IK solution") }
	resp, _ := rig.p.DoCommand(context.Background(), map[string]interface{}{"pick": true})
	if resp["status"] != "complete" || resp["fallback"] != true {
		t.Fatalf("should fall back after every hover is refused: %v", resp)
	}
	from := resp["fallback_from"].(map[string]interface{})
	if !strings.Contains(from["error"].(string), "could not reach any") || len(from["attempts"].([]interface{})) == 0 {
		t.Fatalf("fallback_from should carry the vision attempts: %v", from)
	}
	// The vision pick opened the gripper; the fixed pick opens it again and grabs.
	if !reflect.DeepEqual(rig.grips, []interface{}{"open", "open", "grab"}) {
		t.Fatalf("gripper: %v", rig.grips)
	}
}

func TestNoFallbackWhenVisionSucceedsOrIsNotConfigured(t *testing.T) {
	rig := newStandaloneRig(t, fallbackConfig(), twoBags())
	resp, _ := rig.p.DoCommand(context.Background(), map[string]interface{}{"pick": true})
	if resp["status"] != "complete" || resp["mode"] == modeFixed || len(rig.visited) != 0 {
		t.Fatalf("vision pick should not fall back: %v visited=%v", resp, rig.visited)
	}

	conf := newRobotConfig()
	conf.FixedPickPoses = fixedPoses // poses, but no fallback_to_fixed
	rig = newStandaloneRig(t, conf, noBags())
	resp, _ = rig.p.DoCommand(context.Background(), map[string]interface{}{"pick": true})
	if resp["status"] != "failed" || len(rig.visited) != 0 {
		t.Fatalf("fallback is opt-in: %v visited=%v", resp, rig.visited)
	}
}

func TestNoFallbackAfterReachingABag(t *testing.T) {
	rig := newStandaloneRig(t, fallbackConfig(), twoBags())
	rig.grab = errors.New("gripper fault")
	resp, _ := rig.p.DoCommand(context.Background(), map[string]interface{}{"pick": true})
	if resp["status"] != "failed" || !strings.Contains(resp["error"].(string), "gripper fault") || len(rig.visited) != 0 {
		t.Fatalf("a failure at the bag must not start the fixed pick: %v visited=%v", resp, rig.visited)
	}
}

func TestNoFallbackForDryRunOrHover(t *testing.T) {
	rig := newStandaloneRig(t, fallbackConfig(), twoBags())
	for _, opt := range []string{"dry_run", "hover_only"} {
		resp, _ := rig.p.DoCommand(context.Background(), map[string]interface{}{"pick": true, opt: true})
		if resp["mode"] == modeFixed || len(rig.visited) != 0 {
			t.Fatalf("%s should stay a vision pick: %v", opt, resp)
		}
	}
}

func TestPerCallModeAndFallbackOverrides(t *testing.T) {
	rig := newStandaloneRig(t, fallbackConfig(), noBags())
	resp, _ := rig.p.DoCommand(context.Background(), map[string]interface{}{"pick": true, "fallback_to_fixed": false})
	if resp["status"] != "failed" || len(rig.visited) != 0 {
		t.Fatalf("fallback_to_fixed false should turn the fallback off: %v", resp)
	}
	resp, _ = rig.p.DoCommand(context.Background(), map[string]interface{}{"pick": true, "mode": "fixed"})
	if resp["mode"] != modeFixed || resp["fallback"] != nil || !reflect.DeepEqual(rig.visited, fixedPoses) {
		t.Fatalf("mode fixed should run the fixed pick directly: %v", resp)
	}
	resp, _ = rig.p.DoCommand(context.Background(), map[string]interface{}{"pick": true, "mode": "blind"})
	if resp["status"] != "failed" || !strings.Contains(resp["error"].(string), "unknown mode") {
		t.Fatalf("bad mode: %v", resp)
	}

	// mode fixed with no poses configured.
	plain := newStandaloneRig(t, newRobotConfig(), twoBags())
	resp, _ = plain.p.DoCommand(context.Background(), map[string]interface{}{"pick": true, "mode": "fixed"})
	if resp["status"] != "failed" || !strings.Contains(resp["error"].(string), "fixed_pick_poses") {
		t.Fatalf("fixed without poses: %v", resp)
	}
}

func TestStopDuringTheFallbackDoesNotRetry(t *testing.T) {
	rig, moving := blockingRig(t)
	rig.p.cfg.fixedPoseNames = fixedPoses
	rig.p.cfg.fallbackToFixed = true
	done := make(chan map[string]interface{})
	go func() {
		resp, _ := rig.p.DoCommand(context.Background(), map[string]interface{}{"pick": true})
		done <- resp
	}()
	<-moving
	rig.p.DoCommand(context.Background(), map[string]interface{}{"stop": true})
	resp := <-done
	if resp["status"] != "failed" || !strings.HasPrefix(resp["error"].(string), "stopped:") {
		t.Fatalf("a stopped pick must not fall back: %v", resp)
	}
}
