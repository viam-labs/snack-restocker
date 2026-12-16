package snackrestocker

import (
	"context"
	"errors"
	"reflect"
	"strings"
	"testing"
	"time"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/components/gripper"
	toggleswitch "go.viam.com/rdk/components/switch"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/resource"
	generic "go.viam.com/rdk/services/generic"
	"go.viam.com/rdk/services/motion"
	"go.viam.com/rdk/services/vision"
	"go.viam.com/rdk/testutils/inject"
	injectmotion "go.viam.com/rdk/testutils/inject/motion"
	"go.viam.com/rdk/utils"
)

func f64(v float64) *float64 { return &v }

// standaloneRig is a machine with only a gripper, a vision service, a motion
// service and a tool frame: what a new robot needs for the picker model.
type standaloneRig struct {
	p          *picker
	moves      []r3.Vector
	components []string
	grips      []interface{}
	// visited lists the fixed-pose switches moved to, in order.
	visited []string
	// move, if set, runs inside the fake planner before the move is accepted.
	move func(ctx context.Context) error
	// grab, if set, is the error the gripper's Grab returns.
	grab error
}

func newStandaloneRig(t *testing.T, conf *PickerConfig, sam3Resp map[string]interface{}) *standaloneRig {
	t.Helper()
	rig := &standaloneRig{}
	g := inject.NewGripper(conf.Gripper)
	g.OpenFunc = func(ctx context.Context, extra map[string]interface{}) error {
		rig.grips = append(rig.grips, "open")
		return nil
	}
	g.GrabFunc = func(ctx context.Context, extra map[string]interface{}) (bool, error) {
		rig.grips = append(rig.grips, "grab")
		return rig.grab == nil, rig.grab
	}
	g.DoFunc = func(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
		rig.grips = append(rig.grips, cmd)
		return nil, nil
	}
	v := inject.NewVisionService(conf.Vision)
	v.DoCommandFunc = func(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
		if cmd["command"] != "get_object_point_clouds" {
			t.Fatalf("unexpected vision command: %v", cmd)
		}
		return sam3Resp, nil
	}
	m := injectmotion.NewMotionService(conf.motionName())
	m.MoveFunc = func(ctx context.Context, req motion.MoveReq) (bool, error) {
		if rig.move != nil {
			if err := rig.move(ctx); err != nil {
				return false, err
			}
		}
		rig.components = append(rig.components, req.ComponentName)
		rig.moves = append(rig.moves, req.Destination.Pose().Point())
		return true, nil
	}
	deps := resource.Dependencies{
		gripper.Named(conf.Gripper):         g,
		generic.Named("unrelated-resource"): inject.NewGenericService("unrelated-resource"),
	}
	if conf.Vision != "" {
		deps[vision.Named(conf.Vision)] = v
		deps[motion.Named(conf.motionName())] = m
	}
	for _, name := range conf.FixedPickPoses {
		name := name
		sw := inject.NewSwitch(name)
		sw.SetPositionFunc = func(ctx context.Context, position uint32, extra map[string]interface{}) error {
			if position != goToSavedPose {
				t.Fatalf("%s: SetPosition(%d), want %d", name, position, goToSavedPose)
			}
			rig.visited = append(rig.visited, name)
			return nil
		}
		deps[toggleswitch.Named(name)] = sw
	}
	if conf.StepDelayMs == nil {
		conf.StepDelayMs = f64(0)
	}
	if _, _, err := conf.Validate("picker"); err != nil {
		t.Fatalf("validate: %v", err)
	}
	res, err := NewPicker(context.Background(), deps, generic.Named("picker"), conf, logging.NewTestLogger(t))
	if err != nil {
		t.Fatalf("NewPicker: %v", err)
	}
	rig.p = res.(*picker)
	return rig
}

func newRobotConfig() *PickerConfig {
	return &PickerConfig{Gripper: "right-gripper", Vision: "sam3-vision", TCPFrame: "right-gripper-tcp"}
}

func TestPickerConfigRequiresGripperVisionAndTCPFrame(t *testing.T) {
	for _, missing := range []string{"gripper", "vision", "tcp_frame"} {
		conf := newRobotConfig()
		switch missing {
		case "gripper":
			conf.Gripper = ""
		case "vision":
			conf.Vision = ""
		case "tcp_frame":
			conf.TCPFrame = ""
		}
		if _, _, err := conf.Validate("picker"); err == nil || !strings.Contains(err.Error(), missing) {
			t.Fatalf("missing %s: err=%v", missing, err)
		}
	}
}

func TestPickerConfigDependencies(t *testing.T) {
	conf := newRobotConfig()
	deps, optional, err := conf.Validate("picker")
	if err != nil {
		t.Fatal(err)
	}
	want := []string{"rdk:component:gripper/right-gripper", "rdk:service:vision/sam3-vision", "rdk:service:motion/builtin"}
	if !reflect.DeepEqual(deps, want) || len(optional) != 0 {
		t.Fatalf("deps=%v optional=%v, want %v", deps, optional, want)
	}

	conf.Motion = "planner"
	conf.ViewPose = "bin-view"
	deps, _, _ = conf.Validate("picker")
	want = []string{"rdk:component:gripper/right-gripper", "rdk:service:vision/sam3-vision",
		"rdk:service:motion/planner", "rdk:component:switch/bin-view"}
	if !reflect.DeepEqual(deps, want) {
		t.Fatalf("deps=%v, want %v", deps, want)
	}
}

func TestPickerConfigRejectsBadValues(t *testing.T) {
	zeroBags, rot := 0, []float64{}
	cases := map[string]func(*PickerConfig){
		"grasp_depth_mm":          func(c *PickerConfig) { c.GraspDepthMm = f64(-1) },
		"approach_mm":             func(c *PickerConfig) { c.ApproachMm = f64(0) },
		"hover_above_rim_mm":      func(c *PickerConfig) { c.HoverAboveRimMm = f64(-1) },
		"step_delay_ms":           func(c *PickerConfig) { c.StepDelayMs = f64(-1) },
		"max_bags":                func(c *PickerConfig) { c.MaxBags = &zeroBags },
		"gripper_rotations_deg":   func(c *PickerConfig) { c.GripperRotationsDeg = rot },
		"hover_fallback_tilt_deg": func(c *PickerConfig) { c.HoverFallbackTiltDeg = f64(90) },
		"bin_bounds_mm": func(c *PickerConfig) {
			c.BinBoundsMm = &BinBoundsConfig{Min: Vec3{X: 10}, Max: Vec3{X: 0, Y: 10, Z: 10}}
		},
	}
	for field, set := range cases {
		conf := newRobotConfig()
		set(conf)
		if _, _, err := conf.Validate("picker"); err == nil || !strings.Contains(err.Error(), field) {
			t.Fatalf("%s: err=%v", field, err)
		}
	}
	conf := newRobotConfig()
	conf.HoverFallbackTiltDeg = f64(0) // 0 disables the tilt
	conf.GraspDepthMm = f64(0)
	if _, _, err := conf.Validate("picker"); err != nil {
		t.Fatalf("zero tilt and grasp depth should be allowed: %v", err)
	}
}

func TestPickerSettingsDefaults(t *testing.T) {
	ps := newRobotConfig().settings()
	if ps.motionName != "builtin" || ps.viewPoseName != "" || ps.rimZ != nil || ps.bin != nil ||
		ps.approachMm != 120 || ps.graspDepthMm != 20 || ps.hoverAboveRimMm != 50 || ps.maxBags != 3 ||
		!reflect.DeepEqual(ps.rotations, []float64{0, 90}) || ps.fallbackTiltDeg != 15 ||
		ps.openCmd != nil || ps.closeCmd != nil || ps.stepDelay != time.Second {
		t.Fatalf("defaults: %+v", ps)
	}
}

// A new robot: no view pose, no pose switches, no bin bounds or rim; the
// picker segments from where the arm is and hovers over the best bag.
func TestPickerHoverOnlyOnAMachineWithoutPoseSwitches(t *testing.T) {
	rig := newStandaloneRig(t, newRobotConfig(), twoBags())
	resp, err := rig.p.DoCommand(context.Background(), map[string]interface{}{"pick": true, "hover_only": true})
	if err != nil {
		t.Fatal(err)
	}
	if resp["status"] != "hovering" || resp["pick_snack"] != "hovering" || resp["bag"] != 1 {
		t.Fatalf("hover: %v", resp)
	}
	// Uncapped hover: 120 above bag 1's top (z=100).
	if !reflect.DeepEqual(rig.moves, []r3.Vector{{X: 250, Y: -440, Z: 220}}) {
		t.Fatalf("moves: %v", rig.moves)
	}
	if !reflect.DeepEqual(rig.components, []string{"right-gripper-tcp"}) {
		t.Fatalf("should move the configured tool frame: %v", rig.components)
	}
	if !reflect.DeepEqual(rig.grips, []interface{}{"open"}) {
		t.Fatalf("gripper should open with the standard call: %v", rig.grips)
	}
	status, _ := rig.p.DoCommand(context.Background(), map[string]interface{}{"status": true})
	if status["phase"] != "hovering" || status["command"] != "pick" || status["running"] != false {
		t.Fatalf("status: %v", status)
	}
	if got := phases(status); got[0] != "segmenting" {
		t.Fatalf("no view pose: should segment first: %v", got)
	}
}

func TestPickerViewPose(t *testing.T) {
	sw := inject.NewSwitch("bin-view")
	var positions []uint32
	sw.SetPositionFunc = func(ctx context.Context, position uint32, extra map[string]interface{}) error {
		positions = append(positions, position)
		return nil
	}
	rig := newStandaloneRig(t, newRobotConfig(), twoBags())
	rig.p.cfg.viewPoseName = "bin-view"
	rig.p.viewPose = toggleswitch.Switch(sw)
	resp, _ := rig.p.DoCommand(context.Background(), map[string]interface{}{"pick": true, "dry_run": true})
	if resp["status"] != "planned" || !reflect.DeepEqual(positions, []uint32{goToSavedPose}) {
		t.Fatalf("resp=%v positions=%v", resp, positions)
	}
}

func TestPickerFullPickWithStandardGripperCalls(t *testing.T) {
	rig := newStandaloneRig(t, newRobotConfig(), twoBags())
	resp, _ := rig.p.DoCommand(context.Background(), map[string]interface{}{"pick": true})
	if resp["status"] != "complete" || resp["pick_snack"] != "complete" {
		t.Fatalf("pick: %v", resp)
	}
	if !reflect.DeepEqual(rig.grips, []interface{}{"open", "grab"}) {
		t.Fatalf("gripper: %v", rig.grips)
	}
	if len(rig.moves) != 3 {
		t.Fatalf("hover, descend, lift: %v", rig.moves)
	}
}

func TestPickerConfiguredGripperCommands(t *testing.T) {
	conf := newRobotConfig()
	conf.GripperOpenCommand = map[string]interface{}{"set": 850.0}
	conf.GripperCloseCommand = map[string]interface{}{"set": 30.0}
	rig := newStandaloneRig(t, conf, twoBags())
	resp, _ := rig.p.DoCommand(context.Background(), map[string]interface{}{"pick_snack": true})
	if resp["pick_snack"] != "complete" {
		t.Fatalf("pick: %v", resp)
	}
	want := []interface{}{map[string]interface{}{"set": 850.0}, map[string]interface{}{"set": 30.0}}
	if !reflect.DeepEqual(rig.grips, want) {
		t.Fatalf("gripper: %v, want %v", rig.grips, want)
	}
	steps := resp["steps"].([]interface{})
	if steps[0] != "right-gripper: do_command(set=850)" {
		t.Fatalf("steps: %v", steps)
	}
}

// Option precedence: per-call option > attribute > default.
func TestPickerOptionPrecedence(t *testing.T) {
	grasp := func(rig *standaloneRig, cmd map[string]interface{}) (hoverZ, graspZ float64) {
		cmd["pick"], cmd["dry_run"] = true, true
		resp, _ := rig.p.DoCommand(context.Background(), cmd)
		return resp["hover_mm"].(map[string]interface{})["z"].(float64), resp["grasp_mm"].(map[string]interface{})["z"].(float64)
	}
	// twoBags: bag 1's top is z=100.
	def := newStandaloneRig(t, newRobotConfig(), twoBags())
	if h, g := grasp(def, map[string]interface{}{}); h != 220 || g != 80 {
		t.Fatalf("defaults: hover %v grasp %v", h, g)
	}

	conf := newRobotConfig()
	conf.ApproachMm, conf.GraspDepthMm = f64(60), f64(35)
	cfg := newStandaloneRig(t, conf, twoBags())
	if h, g := grasp(cfg, map[string]interface{}{}); h != 160 || g != 65 {
		t.Fatalf("config: hover %v grasp %v", h, g)
	}
	if h, g := grasp(cfg, map[string]interface{}{"approach_mm": 90.0, "grasp_depth_mm": 10.0}); h != 190 || g != 90 {
		t.Fatalf("call over config: hover %v grasp %v", h, g)
	}
	// Settings are not changed by a call's options.
	if h, g := grasp(cfg, map[string]interface{}{}); h != 160 || g != 65 {
		t.Fatalf("config after override: hover %v grasp %v", h, g)
	}

	// Rim cap: attribute, then a call's hover_above_rim_mm.
	conf = newRobotConfig()
	conf.RimZMm, conf.HoverAboveRimMm = f64(150), f64(20)
	rim := newStandaloneRig(t, conf, twoBags())
	if h, _ := grasp(rim, map[string]interface{}{}); h != 170 {
		t.Fatalf("rim cap from config: hover %v", h)
	}
	if h, _ := grasp(rim, map[string]interface{}{"hover_above_rim_mm": 40.0}); h != 190 {
		t.Fatalf("rim cap from call: hover %v", h)
	}

	// max_bags: config 1, call 2.
	one := 1
	conf = newRobotConfig()
	conf.MaxBags = &one
	mb := newStandaloneRig(t, conf, twoBags())
	resp, _ := mb.p.DoCommand(context.Background(), map[string]interface{}{"pick": true, "dry_run": true})
	if resp["plausible"] != 1 {
		t.Fatalf("max_bags from config: %v", resp)
	}
	resp, _ = mb.p.DoCommand(context.Background(), map[string]interface{}{"pick": true, "dry_run": true, "max_bags": 2.0})
	if resp["plausible"] != 2 {
		t.Fatalf("max_bags from call: %v", resp)
	}
}

func TestPickerBinBounds(t *testing.T) {
	// Bag 1 (x=250) is outside these bounds, bag 2 (x=150) is inside.
	conf := newRobotConfig()
	conf.BinBoundsMm = &BinBoundsConfig{Min: Vec3{X: 100, Y: -500, Z: 0}, Max: Vec3{X: 200, Y: -400, Z: 200}}
	rig := newStandaloneRig(t, conf, twoBags())
	resp, _ := rig.p.DoCommand(context.Background(), map[string]interface{}{"pick": true, "dry_run": true})
	if resp["rejected"] != 1 || resp["center_mm"].(map[string]interface{})["x"] != 150.0 {
		t.Fatalf("should reject the bag outside the bounds: %v", resp)
	}
}

func TestPickerTiltFallbackCanBeDisabled(t *testing.T) {
	conf := newRobotConfig()
	conf.HoverFallbackTiltDeg = f64(0)
	conf.GripperRotationsDeg = []float64{45}
	rig := newStandaloneRig(t, conf, twoBags())
	rig.move = func(ctx context.Context) error { return errors.New("no IK solution") }
	resp, _ := rig.p.DoCommand(context.Background(), map[string]interface{}{"pick": true})
	if resp["status"] != "failed" {
		t.Fatalf("pick: %v", resp)
	}
	attempts := resp["attempts"].([]interface{})
	if len(attempts) != 2 { // one rotation x two bags, no tilted retries
		t.Fatalf("attempts: %v", attempts)
	}
	for _, raw := range attempts {
		if a := raw.(map[string]interface{}); a["rotation_deg"] != 45.0 || a["tilt_deg"] != 0.0 {
			t.Fatalf("attempt: %v", a)
		}
	}
}

// blockingRig is a standalone rig whose first move waits until the pick is
// cancelled, so the test can act while the pick holds the arm.
func blockingRig(t *testing.T) (*standaloneRig, chan struct{}) {
	rig := newStandaloneRig(t, newRobotConfig(), twoBags())
	moving := make(chan struct{})
	rig.move = func(ctx context.Context) error {
		close(moving)
		<-ctx.Done()
		return ctx.Err()
	}
	return rig, moving
}

func TestPickerRefusesASecondPickAndStopCancelsTheFirst(t *testing.T) {
	rig, moving := blockingRig(t)
	done := make(chan map[string]interface{})
	go func() {
		resp, _ := rig.p.DoCommand(context.Background(), map[string]interface{}{"pick": true})
		done <- resp
	}()
	<-moving

	if _, err := rig.p.DoCommand(context.Background(), map[string]interface{}{"pick": true}); !errors.Is(err, errPickRunning) {
		t.Fatalf("second pick: err=%v", err)
	}
	if _, err := rig.p.DoCommand(context.Background(), map[string]interface{}{"pick_snack": true}); !errors.Is(err, errPickRunning) {
		t.Fatalf("second pick_snack: err=%v", err)
	}
	status, _ := rig.p.DoCommand(context.Background(), map[string]interface{}{"get_pick_status": true})
	if status["running"] != true || status["run"] != 1 {
		t.Fatalf("a refused pick must not replace the running one's status: %v", status)
	}

	stop, _ := rig.p.DoCommand(context.Background(), map[string]interface{}{"stop": true})
	if stop["stopped"] != true {
		t.Fatalf("stop: %v", stop)
	}
	resp := <-done
	if resp["status"] != "failed" || !strings.HasPrefix(resp["error"].(string), "stopped:") {
		t.Fatalf("stopped pick: %v", resp)
	}
	status, _ = rig.p.DoCommand(context.Background(), map[string]interface{}{"status": true})
	if status["running"] != false || status["phase"] != "failed" {
		t.Fatalf("status after stop: %v", status)
	}

	// The arm is free again.
	rig.move = nil
	resp, err := rig.p.DoCommand(context.Background(), map[string]interface{}{"pick": true, "hover_only": true})
	if err != nil || resp["status"] != "hovering" {
		t.Fatalf("pick after stop: %v %v", resp, err)
	}
	if stop, _ := rig.p.DoCommand(context.Background(), map[string]interface{}{"stop": true}); stop["stopped"] != false {
		t.Fatalf("stop with nothing running: %v", stop)
	}
}

func TestRestockerPickAndPlaceHoldsThePickLock(t *testing.T) {
	rig := withPlacePoses(newPickRig(t, twoBags()))
	moving := make(chan struct{})
	release := make(chan struct{})
	rig.refuse = func(p r3.Vector, a graspAngle) bool {
		select {
		case <-moving:
		default:
			close(moving)
			<-release
		}
		return false
	}
	done := make(chan struct{})
	go func() {
		rig.s.DoCommand(context.Background(), map[string]interface{}{"pick_and_place": true})
		close(done)
	}()
	<-moving
	if _, err := rig.s.DoCommand(context.Background(), map[string]interface{}{"pick_snack": true}); !errors.Is(err, errPickRunning) {
		t.Fatalf("pick_snack during pick_and_place: err=%v", err)
	}
	close(release)
	<-done
}

func TestPickerUnknownCommand(t *testing.T) {
	rig := newStandaloneRig(t, newRobotConfig(), twoBags())
	resp, _ := rig.p.DoCommand(context.Background(), map[string]interface{}{"restock": true})
	if resp["error"] == nil || resp["supported_commands"] == nil {
		t.Fatalf("usage: %v", resp)
	}
}

func TestPickStatusSensorOnPicker(t *testing.T) {
	rig := newStandaloneRig(t, newRobotConfig(), twoBags())
	rig.p.DoCommand(context.Background(), map[string]interface{}{"pick": true, "dry_run": true})
	readings, err := (&pickStatusSensor{restocker: rig.p}).Readings(context.Background(), nil)
	if err != nil || readings["phase"] != "planned" || readings["command"] != "pick" {
		t.Fatalf("readings=%v err=%v", readings, err)
	}
}

func TestPickStatusConfigPickerAttribute(t *testing.T) {
	deps, _, err := (&PickStatusConfig{Picker: "picker"}).Validate("path")
	if err != nil || !reflect.DeepEqual(deps, []string{"picker"}) {
		t.Fatalf("picker: deps=%v err=%v", deps, err)
	}
	if _, _, err := (&PickStatusConfig{Picker: "picker", Restocker: "code-1"}).Validate("path"); err == nil {
		t.Fatal("picker and restocker naming different services should be an error")
	}
	if deps, _, err := (&PickStatusConfig{Picker: "code-1", Restocker: "code-1"}).Validate("path"); err != nil || deps[0] != "code-1" {
		t.Fatalf("same name twice: deps=%v err=%v", deps, err)
	}
}

// The README example config, as the module framework decodes attributes.
func TestPickerConfigFromAttributes(t *testing.T) {
	conf, err := resource.TransformAttributeMap[*PickerConfig](utils.AttributeMap{
		"gripper": "right-gripper", "vision": "sam3-vision", "tcp_frame": "right-gripper-tcp",
		"rim_z_mm": 360.0, "max_bags": 2.0, "gripper_rotations_deg": []interface{}{0.0, 45.0, 90.0},
		"gripper_open_command":  map[string]interface{}{"set": 850.0},
		"gripper_close_command": map[string]interface{}{"set": 30.0},
		"bin_bounds_mm": map[string]interface{}{
			"min": map[string]interface{}{"x": -27.5, "y": -616.5, "z": -50.0},
			"max": map[string]interface{}{"x": 527.5, "y": -261.5, "z": 450.0},
		},
	})
	if err != nil {
		t.Fatal(err)
	}
	if _, _, err := conf.Validate("picker"); err != nil {
		t.Fatal(err)
	}
	ps := conf.settings()
	if *ps.rimZ != 360 || ps.maxBags != 2 || len(ps.rotations) != 3 || ps.openCmd["set"] != 850.0 ||
		ps.bin == nil || ps.bin.max.X != 527.5 {
		t.Fatalf("settings: %+v", ps)
	}
}
