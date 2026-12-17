package snackrestocker

import (
	"context"
	"errors"
	"fmt"
	"sort"
	"strings"
	"sync"
	"sync/atomic"
	"time"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/app"
	"go.viam.com/rdk/components/gripper"
	toggleswitch "go.viam.com/rdk/components/switch"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/resource"
	generic "go.viam.com/rdk/services/generic"
	"go.viam.com/rdk/services/motion"
	"go.viam.com/rdk/services/vision"
)

// Picker is a standalone bin pick. In vision mode it finds a snack bag with a
// segmenting vision service, grabs it and lifts it; it needs only a gripper,
// the vision service, a motion service and the gripper's tool frame. In fixed
// mode it replays three saved poses (find, reach, lift) with no vision at all,
// and fallback_to_fixed runs that fixed pick when the vision pick finds no bag
// it can reach. Every robot-specific value is an attribute.
var Picker = resource.NewModel("viam", "snack-restocker", "picker")

func init() {
	resource.RegisterService(generic.API, Picker,
		resource.Registration[resource.Resource, *PickerConfig]{
			Constructor: newPickerService,
		},
	)
}

// Defaults for the picker model.
const (
	defaultMotionName           = "builtin"
	defaultApproachMm           = 120.0 // hover height above the top of the bag
	defaultGraspDepthMm         = 20.0  // how far below the top of the bag to close
	defaultHoverAboveRimMm      = 50.0  // highest hover, above the bin rim
	defaultMaxBags              = 3     // plausible bags to try before giving up
	defaultHoverFallbackTiltDeg = 15.0  // tilt retried for a refused straight-down hover
	defaultStepDelayMs          = 1000.0
)

// Gripper rotations about the vertical to try for each bag, in degrees, by
// default. 90 turns the claws parallel to a bin wall the bag is lying against.
var defaultGripperRotations = []float64{0, 90}

// erh:vmodutils:arm-position-saver switches: SetPosition(1) records a pose,
// SetPosition(2) goes to the saved pose.
const goToSavedPose = 2

// Vec3 is an {x, y, z} point in mm.
type Vec3 struct {
	X float64 `json:"x"`
	Y float64 `json:"y"`
	Z float64 `json:"z"`
}

func (v Vec3) r3() r3.Vector { return r3.Vector{X: v.X, Y: v.Y, Z: v.Z} }

// BinBoundsConfig is the box, in world mm, that a real bag's center can be in.
type BinBoundsConfig struct {
	Min Vec3 `json:"min"`
	Max Vec3 `json:"max"`
}

// Pick modes.
const (
	modeVision = "vision"
	modeFixed  = "fixed"
)

// PickerConfig configures the picker model.
type PickerConfig struct {
	Gripper  string `json:"gripper"`
	Vision   string `json:"vision,omitempty"`
	TCPFrame string `json:"tcp_frame,omitempty"`

	// Mode is "vision" (default) or "fixed".
	Mode string `json:"mode,omitempty"`
	// FixedPickPoses are the find, reach and lift pose switches the fixed pick
	// replays, in that order.
	FixedPickPoses []string `json:"fixed_pick_poses,omitempty"`
	// FallbackToFixed runs the fixed pick when a vision pick finds no bag it
	// can reach.
	FallbackToFixed bool `json:"fallback_to_fixed,omitempty"`

	Motion   string `json:"motion,omitempty"`
	ViewPose string `json:"view_pose,omitempty"`
	// Camera is passed to the vision service's standard GetObjectPointClouds,
	// used when the service has no get_object_point_clouds DoCommand.
	Camera string `json:"camera,omitempty"`

	RimZMm          *float64         `json:"rim_z_mm,omitempty"`
	BinBoundsMm     *BinBoundsConfig `json:"bin_bounds_mm,omitempty"`
	HoverAboveRimMm *float64         `json:"hover_above_rim_mm,omitempty"`
	ApproachMm      *float64         `json:"approach_mm,omitempty"`
	GraspDepthMm    *float64         `json:"grasp_depth_mm,omitempty"`
	MaxBags         *int             `json:"max_bags,omitempty"`

	GripperRotationsDeg  []float64 `json:"gripper_rotations_deg,omitempty"`
	HoverFallbackTiltDeg *float64  `json:"hover_fallback_tilt_deg,omitempty"`

	GripperOpenCommand  map[string]interface{} `json:"gripper_open_command,omitempty"`
	GripperCloseCommand map[string]interface{} `json:"gripper_close_command,omitempty"`

	StepDelayMs *float64 `json:"step_delay_ms,omitempty"`
}

// Validate requires the gripper always; the vision service and tool frame
// unless mode is fixed; and fixed_pick_poses for fixed mode or
// fallback_to_fixed. It returns every resource it names as a required
// dependency.
func (cfg *PickerConfig) Validate(path string) ([]string, []string, error) {
	if cfg.Gripper == "" {
		return nil, nil, resource.NewConfigValidationFieldRequiredError(path, "gripper")
	}
	switch cfg.Mode {
	case "", modeVision, modeFixed:
	default:
		return nil, nil, fmt.Errorf("%s: mode must be %q or %q, got %q", path, modeVision, modeFixed, cfg.Mode)
	}
	if cfg.Mode != modeFixed && cfg.Vision == "" {
		return nil, nil, resource.NewConfigValidationFieldRequiredError(path, "vision")
	}
	if cfg.Vision != "" && cfg.TCPFrame == "" {
		return nil, nil, resource.NewConfigValidationFieldRequiredError(path, "tcp_frame")
	}
	if cfg.FixedPickPoses != nil || cfg.Mode == modeFixed || cfg.FallbackToFixed {
		if len(cfg.FixedPickPoses) != 3 {
			return nil, nil, fmt.Errorf("%s: fixed_pick_poses must list 3 pose switches (find, reach, lift), got %d",
				path, len(cfg.FixedPickPoses))
		}
		for _, name := range cfg.FixedPickPoses {
			if name == "" {
				return nil, nil, fmt.Errorf("%s: fixed_pick_poses must not contain an empty name", path)
			}
		}
	}
	nonNegative := map[string]*float64{
		"hover_above_rim_mm": cfg.HoverAboveRimMm,
		"grasp_depth_mm":     cfg.GraspDepthMm,
		"step_delay_ms":      cfg.StepDelayMs,
	}
	for name, v := range nonNegative {
		if v != nil && *v < 0 {
			return nil, nil, fmt.Errorf("%s: %s must be 0 or more, got %v", path, name, *v)
		}
	}
	if cfg.ApproachMm != nil && *cfg.ApproachMm <= 0 {
		return nil, nil, fmt.Errorf("%s: approach_mm must be more than 0, got %v", path, *cfg.ApproachMm)
	}
	if cfg.MaxBags != nil && *cfg.MaxBags < 1 {
		return nil, nil, fmt.Errorf("%s: max_bags must be 1 or more, got %v", path, *cfg.MaxBags)
	}
	if cfg.GripperRotationsDeg != nil && len(cfg.GripperRotationsDeg) == 0 {
		return nil, nil, fmt.Errorf("%s: gripper_rotations_deg must list at least one rotation", path)
	}
	if t := cfg.HoverFallbackTiltDeg; t != nil && (*t < 0 || *t >= 90) {
		return nil, nil, fmt.Errorf("%s: hover_fallback_tilt_deg must be from 0 (off) to under 90, got %v", path, *t)
	}
	if b := cfg.BinBoundsMm; b != nil && (b.Min.X > b.Max.X || b.Min.Y > b.Max.Y || b.Min.Z > b.Max.Z) {
		return nil, nil, fmt.Errorf("%s: bin_bounds_mm min must not exceed max on any axis", path)
	}

	deps := []string{gripper.Named(cfg.Gripper).String()}
	if cfg.Vision != "" {
		deps = append(deps, vision.Named(cfg.Vision).String(), motion.Named(cfg.motionName()).String())
	}
	if cfg.ViewPose != "" {
		deps = append(deps, toggleswitch.Named(cfg.ViewPose).String())
	}
	for _, name := range cfg.FixedPickPoses {
		if dep := toggleswitch.Named(name).String(); !containsString(deps, dep) {
			deps = append(deps, dep)
		}
	}
	return deps, nil, nil
}

func (cfg *PickerConfig) motionName() string {
	if cfg.Motion == "" {
		return defaultMotionName
	}
	return cfg.Motion
}

// settings resolves the config against the defaults.
func (cfg *PickerConfig) settings() pickSettings {
	orDefault := func(v *float64, d float64) float64 {
		if v != nil {
			return *v
		}
		return d
	}
	ps := pickSettings{
		gripperName:     cfg.Gripper,
		visionName:      cfg.Vision,
		motionName:      cfg.motionName(),
		tcpFrame:        cfg.TCPFrame,
		viewPoseName:    cfg.ViewPose,
		cameraName:      cfg.Camera,
		rimZ:            cfg.RimZMm,
		hoverAboveRimMm: orDefault(cfg.HoverAboveRimMm, defaultHoverAboveRimMm),
		approachMm:      orDefault(cfg.ApproachMm, defaultApproachMm),
		graspDepthMm:    orDefault(cfg.GraspDepthMm, defaultGraspDepthMm),
		maxBags:         defaultMaxBags,
		rotations:       defaultGripperRotations,
		fallbackTiltDeg: orDefault(cfg.HoverFallbackTiltDeg, defaultHoverFallbackTiltDeg),
		openCmd:         cfg.GripperOpenCommand,
		closeCmd:        cfg.GripperCloseCommand,
		stepDelay:       time.Duration(orDefault(cfg.StepDelayMs, defaultStepDelayMs) * float64(time.Millisecond)),
		mode:            cfg.Mode,
		fixedPoseNames:  cfg.FixedPickPoses,
		fallbackToFixed: cfg.FallbackToFixed,
	}
	if cfg.MaxBags != nil {
		ps.maxBags = *cfg.MaxBags
	}
	if len(cfg.GripperRotationsDeg) > 0 {
		ps.rotations = cfg.GripperRotationsDeg
	}
	if b := cfg.BinBoundsMm; b != nil {
		ps.bin = &binBounds{min: b.Min.r3(), max: b.Max.r3()}
	}
	return ps
}

// pickSettings is everything robot-specific about a pick.
type pickSettings struct {
	gripperName  string
	visionName   string
	motionName   string
	tcpFrame     string
	viewPoseName string // "" segments from the current pose
	cameraName   string // camera for the standard GetObjectPointClouds call

	rimZ *float64   // nil: no hover cap
	bin  *binBounds // nil: no position check on segments

	hoverAboveRimMm float64
	approachMm      float64
	graspDepthMm    float64
	maxBags         int

	rotations       []float64
	fallbackTiltDeg float64 // 0 disables the tilted retry

	// nil: use the standard gripper Open / Grab calls.
	openCmd, closeCmd map[string]interface{}

	stepDelay time.Duration

	mode            string   // "" or "vision": the vision pick; "fixed": the fixed pick
	fixedPoseNames  []string // find, reach, lift; nil: no fixed pick
	fallbackToFixed bool     // run the fixed pick when the vision pick finds no reachable bag
}

// withOverrides returns the settings with any per-call options in cmd applied.
func (ps pickSettings) withOverrides(cmd map[string]interface{}) pickSettings {
	if v, ok := cmd["approach_mm"].(float64); ok {
		ps.approachMm = v
	}
	if v, ok := cmd["grasp_depth_mm"].(float64); ok {
		ps.graspDepthMm = v
	}
	if v, ok := cmd["hover_above_rim_mm"].(float64); ok {
		ps.hoverAboveRimMm = v
	}
	if v, ok := cmd["max_bags"].(float64); ok && v >= 1 {
		ps.maxBags = int(v)
	}
	return ps
}

// picker runs picks: the vision pick, the fixed pick, or the first falling
// back to the second. Placing the bag is the restock coordinator's job.
type picker struct {
	resource.AlwaysRebuild

	name   resource.Name
	logger logging.Logger
	cfg    pickSettings

	gripper  gripper.Gripper
	vision   vision.Service      // nil on a fixed-only picker
	motion   motion.Service      // nil on a fixed-only picker
	viewPose toggleswitch.Switch // nil: segment from the current pose
	// The fixed pick's find, reach and lift switches; nil without fixed_pick_poses.
	fixedPoses []toggleswitch.Switch

	// standardSegments is set once the vision service turns out to have no
	// get_object_point_clouds DoCommand; later picks call the standard
	// GetObjectPointClouds directly.
	standardSegments atomic.Bool

	// Per-pick snapshots; uploadSnapshot overrides the upload in tests.
	uploadSnapshot snapshotUploader
	viamClientMu   sync.Mutex
	viamClient     *app.ViamClient

	status pickStatus

	// runMu guards cancelRun, which is set while a pick holds the arm.
	runMu     sync.Mutex
	cancelRun context.CancelFunc
}

func newPicker(
	name resource.Name, logger logging.Logger, cfg pickSettings,
	g gripper.Gripper, visionSvc vision.Service, motionSvc motion.Service, viewPose toggleswitch.Switch,
) *picker {
	return &picker{
		name:     name,
		logger:   logger,
		cfg:      cfg,
		gripper:  g,
		vision:   visionSvc,
		motion:   motionSvc,
		viewPose: viewPose,
	}
}

func newPickerService(ctx context.Context, deps resource.Dependencies, rawConf resource.Config, logger logging.Logger) (resource.Resource, error) {
	conf, err := resource.NativeConfig[*PickerConfig](rawConf)
	if err != nil {
		return nil, err
	}
	return NewPicker(ctx, deps, rawConf.ResourceName(), conf, logger)
}

// NewPicker builds the picker model from its dependencies.
func NewPicker(ctx context.Context, deps resource.Dependencies, name resource.Name, conf *PickerConfig, logger logging.Logger) (resource.Resource, error) {
	g, err := gripper.FromDependencies(deps, conf.Gripper)
	if err != nil {
		return nil, err
	}
	// Vision and motion are nil on a fixed-only picker.
	var visionSvc vision.Service
	var motionSvc motion.Service
	if conf.Vision != "" {
		if visionSvc, err = vision.FromDependencies(deps, conf.Vision); err != nil {
			return nil, err
		}
		if motionSvc, err = motion.FromDependencies(deps, conf.motionName()); err != nil {
			return nil, err
		}
	}
	var viewPose toggleswitch.Switch
	if conf.ViewPose != "" {
		if viewPose, err = toggleswitch.FromDependencies(deps, conf.ViewPose); err != nil {
			return nil, err
		}
	}
	pk := newPicker(name, logger, conf.settings(), g, visionSvc, motionSvc, viewPose)
	for _, poseName := range conf.FixedPickPoses {
		sw, err := toggleswitch.FromDependencies(deps, poseName)
		if err != nil {
			return nil, err
		}
		pk.fixedPoses = append(pk.fixedPoses, sw)
	}
	return pk, nil
}

func (p *picker) Name() resource.Name { return p.name }

// errPickRunning is returned when a pick is asked for while one holds the arm.
var errPickRunning = errors.New(`a pick is already running; send {"stop": true} to cancel it`)

// begin claims the arm for one run and returns a context that stop cancels,
// and the func that releases the arm. It fails if a run is already going.
func (p *picker) begin(ctx context.Context) (context.Context, func(), error) {
	p.runMu.Lock()
	defer p.runMu.Unlock()
	if p.cancelRun != nil {
		return nil, nil, errPickRunning
	}
	runCtx, cancel := context.WithCancel(ctx)
	p.cancelRun = cancel
	return runCtx, func() {
		p.runMu.Lock()
		p.cancelRun = nil
		p.runMu.Unlock()
		cancel()
	}, nil
}

// stop cancels the running pick, if any, and reports whether there was one.
func (p *picker) stop() bool {
	p.runMu.Lock()
	defer p.runMu.Unlock()
	if p.cancelRun == nil {
		return false
	}
	p.cancelRun()
	return true
}

// pick runs one pick as command ("pick" or "pick_snack"), holding the arm. A
// failed pick is reported in the result, not as an error; the error is only
// for a pick refused because another is running.
func (p *picker) pick(ctx context.Context, cmd map[string]interface{}, command string) (map[string]interface{}, error) {
	runCtx, done, err := p.begin(ctx)
	if err != nil {
		return nil, err
	}
	defer done()
	p.statusStart(command)
	result, err := p.runMode(runCtx, cmd)
	if err != nil {
		if runCtx.Err() != nil && ctx.Err() == nil {
			err = fmt.Errorf("stopped: %w", err)
		}
		p.logger.Errorf("%s failed: %v", command, err)
		p.statusFinish("failed", err.Error())
		return map[string]interface{}{"pick_snack": "failed", "status": "failed", "error": err.Error()}, nil
	}
	p.finishFromResult(result, "pick_snack")
	return result, nil
}

// runMode runs the pick in the mode the call or config asks for, falling back
// from a vision pick to the fixed pick when that is configured and the vision
// pick found no bag it could reach.
func (p *picker) runMode(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
	mode := p.cfg.mode
	if v, ok := cmd["mode"].(string); ok && v != "" {
		mode = v
	}
	fallback := p.cfg.fallbackToFixed
	if v, ok := cmd["fallback_to_fixed"].(bool); ok {
		fallback = v
	}
	switch mode {
	case modeFixed:
		return p.runFixedPick(ctx, cmd, nil)
	case "", modeVision:
	default:
		return nil, fmt.Errorf("unknown mode %q; use %q or %q", mode, modeVision, modeFixed)
	}

	result, err := p.runPick(ctx, cmd)
	if !fallback || ctx.Err() != nil {
		return result, err
	}
	var noBag noBagError
	var reason string
	switch {
	case err != nil && errors.As(err, &noBag):
		reason = err.Error()
	case err == nil && result["status"] == "failed":
		reason, _ = result["error"].(string)
	default:
		// Success, a dry run or hover, or a failure at or after the bag:
		// nothing to fall back from.
		return result, err
	}
	p.logger.Infof("vision pick found no reachable bag (%s); running the fixed pick", reason)
	p.statusEvent("fallback_fixed", "vision pick found no reachable bag; running the fixed pick", map[string]interface{}{
		"fallback_reason": reason,
	})
	from := map[string]interface{}{"mode": modeVision, "status": "failed", "error": reason}
	if result != nil {
		from["attempts"] = result["attempts"]
		from["candidates"] = result["candidates"]
	}
	return p.runFixedPick(ctx, cmd, from)
}

// runFixedPick replays the fixed pick: go to the find pose and open the
// gripper, go to the reach pose and close it, then go to the lift pose. It uses
// no vision, so it only grabs a bag if one is where the reach pose was taught.
// fallbackFrom, when set, is the vision pick it replaces.
func (p *picker) runFixedPick(ctx context.Context, cmd map[string]interface{}, fallbackFrom map[string]interface{}) (map[string]interface{}, error) {
	if len(p.fixedPoses) != 3 {
		return nil, errors.New("the fixed pick needs fixed_pick_poses: the find, reach and lift pose switches")
	}
	dryRun, _ := cmd["dry_run"].(bool)
	hoverOnly, _ := cmd["hover_only"].(bool)
	names := p.cfg.fixedPoseNames
	steps := []interface{}{}
	step := 0
	next := func() int {
		step++
		return step
	}
	result := map[string]interface{}{"mode": modeFixed, "dry_run": dryRun, "hover_only": hoverOnly, "poses": names}
	if fallbackFrom != nil {
		result["fallback"] = true
		result["fallback_from"] = fallbackFrom
	}
	finish := func(status string) map[string]interface{} {
		result["pick_snack"] = status
		result["status"] = status
		result["steps"] = steps
		result["steps_completed"] = step
		return result
	}
	p.statusEvent("", "", map[string]interface{}{"mode": modeFixed, "target": nil})
	if dryRun {
		return finish("planned"), nil
	}

	p.statusEvent("fixed_find", "moving to "+names[0], nil)
	if err := p.goToPose(ctx, p.fixedPoses[0], names[0], next(), &steps); err != nil {
		return nil, err
	}
	if err := p.openGripper(ctx, next(), &steps); err != nil {
		return nil, err
	}
	if hoverOnly {
		return finish("hovering"), nil
	}
	p.statusEvent("fixed_reach", "moving to "+names[1], nil)
	if err := p.goToPose(ctx, p.fixedPoses[1], names[1], next(), &steps); err != nil {
		return nil, err
	}
	p.statusEvent("gripping", "closing gripper at "+names[1], nil)
	if err := p.closeGripper(ctx, next(), &steps); err != nil {
		return nil, err
	}
	p.statusEvent("lifting", "moving to "+names[2], nil)
	if err := p.goToPose(ctx, p.fixedPoses[2], names[2], next(), &steps); err != nil {
		return nil, err
	}
	return finish("complete"), nil
}

// noBagError marks a vision pick that ended before reaching any bag: the
// vision service failed or found no plausible bag. A fallback may follow it.
type noBagError struct{ error }

func (e noBagError) Unwrap() error { return e.error }

func containsString(list []string, s string) bool {
	for _, v := range list {
		if v == s {
			return true
		}
	}
	return false
}

// DoCommand implements the picker contract: pick (alias pick_snack), status
// (alias get_pick_status) and stop.
func (p *picker) DoCommand(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
	if v, _ := cmd["pick"].(bool); v {
		return p.pick(ctx, cmd, "pick")
	}
	if v, _ := cmd["pick_snack"].(bool); v {
		return p.pick(ctx, cmd, "pick_snack")
	}
	if _, ok := cmd["status"]; ok {
		return p.statusReport(true), nil
	}
	if _, ok := cmd["get_pick_status"]; ok {
		return p.statusReport(true), nil
	}
	if _, ok := cmd["stop"]; ok {
		if p.stop() {
			return map[string]interface{}{"stop": true, "stopped": true}, nil
		}
		return map[string]interface{}{"stop": true, "stopped": false, "message": "no pick is running"}, nil
	}
	keys := make([]interface{}, 0, len(cmd))
	for k := range cmd {
		keys = append(keys, k)
	}
	return map[string]interface{}{
		"error": fmt.Sprintf("unknown command: %v", keys),
		"usage": `send {"pick": true} to find, grab and lift a snack bag ` +
			`(options: mode ("vision" or "fixed"), fallback_to_fixed, dry_run, hover_only, ` +
			`approach_mm, grasp_depth_mm, hover_above_rim_mm, max_bags), ` +
			`{"status": true} for the live status of the current or last pick, ` +
			`or {"stop": true} to cancel a running pick`,
		"supported_commands": []interface{}{"pick", "pick_snack", "status", "get_pick_status", "stop"},
	}, nil
}

func (p *picker) Status(ctx context.Context) (map[string]interface{}, error) {
	return p.statusReport(false), nil
}

func (p *picker) Close(context.Context) error {
	p.stop()
	p.closeDataClient()
	return nil
}

// goToViewPose moves to the pose saved on the view-pose switch.
func (p *picker) goToViewPose(ctx context.Context, step int, steps *[]interface{}) error {
	return p.goToPose(ctx, p.viewPose, p.cfg.viewPoseName, step, steps)
}

// goToPose moves to the pose saved on an arm-position-saver switch.
func (p *picker) goToPose(ctx context.Context, sw toggleswitch.Switch, name string, step int, steps *[]interface{}) error {
	p.logger.Infof("pick step %d: moving to saved pose '%s'", step, name)
	if err := sw.SetPosition(ctx, goToSavedPose, nil); err != nil {
		return err
	}
	if err := sleep(ctx, p.cfg.stepDelay); err != nil {
		return err
	}
	*steps = append(*steps, fmt.Sprintf("%s: set_position(%d)", name, goToSavedPose))
	return nil
}

func (p *picker) openGripper(ctx context.Context, step int, steps *[]interface{}) error {
	return p.gripperAction(ctx, "open", p.cfg.openCmd, step, steps)
}

func (p *picker) closeGripper(ctx context.Context, step int, steps *[]interface{}) error {
	return p.gripperAction(ctx, "grab", p.cfg.closeCmd, step, steps)
}

// gripperAction sends the configured DoCommand, or the standard Open / Grab
// call when none is configured.
func (p *picker) gripperAction(ctx context.Context, action string, doCmd map[string]interface{}, step int, steps *[]interface{}) error {
	var desc string
	switch {
	case doCmd != nil:
		desc = "do_command(" + formatCommand(doCmd) + ")"
		p.logger.Infof("pick step %d: %s gripper with %s", step, action, desc)
		if _, err := p.gripper.DoCommand(ctx, doCmd); err != nil {
			return fmt.Errorf("gripper %s: %w", action, err)
		}
	case action == "open":
		desc = "open"
		p.logger.Infof("pick step %d: opening gripper", step)
		if err := p.gripper.Open(ctx, nil); err != nil {
			return fmt.Errorf("gripper open: %w", err)
		}
	default:
		desc = "grab"
		p.logger.Infof("pick step %d: closing gripper", step)
		if _, err := p.gripper.Grab(ctx, nil); err != nil {
			return fmt.Errorf("gripper grab: %w", err)
		}
	}
	if err := sleep(ctx, p.cfg.stepDelay); err != nil {
		return err
	}
	*steps = append(*steps, fmt.Sprintf("%s: %s", p.cfg.gripperName, desc))
	return nil
}

// formatCommand renders a DoCommand map as "k=v" pairs in key order.
func formatCommand(cmd map[string]interface{}) string {
	keys := make([]string, 0, len(cmd))
	for k := range cmd {
		keys = append(keys, k)
	}
	sort.Strings(keys)
	parts := make([]string, 0, len(keys))
	for _, k := range keys {
		parts = append(parts, fmt.Sprintf("%s=%v", k, cmd[k]))
	}
	return strings.Join(parts, ",")
}

func sleep(ctx context.Context, d time.Duration) error {
	select {
	case <-ctx.Done():
		return ctx.Err()
	case <-time.After(d):
		return nil
	}
}
