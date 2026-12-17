package snackrestocker

import (
	"context"
	"errors"
	"fmt"
	"math"

	"strings"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/motionplan"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/services/motion"
	"go.viam.com/rdk/spatialmath"
	viz "go.viam.com/rdk/vision"
	"google.golang.org/grpc/codes"
	"google.golang.org/grpc/status"
)

// Vision-guided pick: look at the bin, ask the vision service for the
// highest-confidence snack bag, and grab it from above. Every robot-specific
// value comes from pickSettings (see picker.go).

// A capped hover still stays this far above the top of the bag.
const minApproachMm = 30.0

// hoverHeight is approachMm above the bag, capped near the bin rim when rimZ is
// set: a high hover far from the arm base has no straight-down IK solution on
// the xArm6. With no rimZ the hover is always approachMm above the bag.
func hoverHeight(topZ, approachMm, aboveRimMm float64, rimZ *float64) float64 {
	if rimZ == nil {
		return topZ + approachMm
	}
	capped := math.Max(*rimZ+aboveRimMm, topZ+minApproachMm)
	return math.Min(topZ+approachMm, capped)
}

// binBounds is the box a real snack bag can be in, in the world frame.
// Segments outside it come from bad depth readings, such as far-away
// background pixels in a mask.
type binBounds struct {
	min, max r3.Vector
}

func (b *binBounds) contains(p r3.Vector) bool {
	return p.X >= b.min.X && p.X <= b.max.X && p.Y >= b.min.Y && p.Y <= b.max.Y && p.Z >= b.min.Z && p.Z <= b.max.Z
}

func (b *binBounds) center() r3.Vector {
	return b.min.Add(b.max).Mul(0.5)
}

// Largest side of a plausible snack bag, in mm. Smaller segments are
// fragments; larger ones include points that are not on the bag.
const (
	minBagSizeMm = 40.0
	maxBagSizeMm = 400.0
)

// graspAngle is one way to come at a bag.
type graspAngle struct {
	rotationDeg float64
	tiltDeg     float64
}

func straightDownAngles(rotations []float64) []graspAngle {
	angles := make([]graspAngle, 0, len(rotations))
	for _, rot := range rotations {
		angles = append(angles, graspAngle{rotationDeg: rot})
	}
	return angles
}

// Straight-line tolerance for the descend and lift moves.
var straightDown = &motionplan.Constraints{
	LinearConstraint: []motionplan.LinearConstraint{{LineToleranceMm: 10, OrientationToleranceDegs: 5}},
}

// snackTarget is a plausible SAM3 segment, in the world frame.
type snackTarget struct {
	// index is the segment's position in sam3-vision's response.
	index      int
	label      string
	confidence float64
	center     r3.Vector
	topZ       float64
}

// toolOrientation points the tool down (-Z in world), rotated about the
// vertical, and tilted off vertical in the direction of tiltDirection(p, bin).
func toolOrientation(p r3.Vector, a graspAngle, bin *binBounds) *spatialmath.OrientationVectorDegrees {
	if a.tiltDeg == 0 {
		return &spatialmath.OrientationVectorDegrees{OZ: -1, Theta: a.rotationDeg}
	}
	lean := tiltDirection(p, bin)
	sin, cos := math.Sincos(a.tiltDeg * math.Pi / 180)
	return &spatialmath.OrientationVectorDegrees{OX: lean.X * sin, OY: lean.Y * sin, OZ: -cos, Theta: a.rotationDeg}
}

// tiltDirection is the horizontal unit vector from the bin center to p. Tilting
// the tool that way leans the wrist toward the bin center: off the nearest wall,
// and toward the arm base for bags on the far side. With no bin bounds it
// leans away from the world origin, which is usually the arm base.
func tiltDirection(p r3.Vector, bin *binBounds) r3.Vector {
	froms := []r3.Vector{{}}
	if bin != nil {
		froms = []r3.Vector{bin.center(), {}}
	}
	for _, from := range froms {
		d := r3.Vector{X: p.X - from.X, Y: p.Y - from.Y}
		if d.Norm() > 10 {
			return d.Normalize()
		}
	}
	return r3.Vector{X: 1}
}

func toolPose(p r3.Vector, a graspAngle, bin *binBounds) *referenceframe.PoseInFrame {
	return referenceframe.NewPoseInFrame(referenceframe.World, spatialmath.NewPose(p, toolOrientation(p, a, bin)))
}

func vec(v r3.Vector) map[string]interface{} {
	return map[string]interface{}{"x": v.X, "y": v.Y, "z": v.Z}
}

// sam3Scan is one look at the bin: the plausible bags, best-first, plus what
// the per-pick snapshot needs.
type sam3Scan struct {
	targets []*snackTarget
	total   int
	// snapshotID names sam3-vision's saved frame and masks; empty if it has none.
	snapshotID string
	// notes is the snapshot label for each segment, by its index in the response.
	notes map[int]string
	// failed holds the indices of segments the arm tried and could not reach.
	failed map[int]bool
}

// findSnacks asks the vision service for segments (sorted best-first) and returns
// the ones that could be a real bag in the bin, in the same order. The scan
// is returned with the error when there are segments but none is plausible.
func (p *picker) findSnacks(ctx context.Context) (*sam3Scan, error) {
	objects, snapshotID, err := p.segments(ctx)
	if err != nil {
		return nil, err
	}
	scan := &sam3Scan{total: len(objects), snapshotID: snapshotID, notes: map[int]string{}, failed: map[int]bool{}}
	if len(objects) == 0 {
		return scan, errors.New("no snack bags found")
	}
	var reasons []string
	for i, raw := range objects {
		target, reason := parseSnack(raw, p.cfg.bin)
		if target == nil {
			p.logger.Debugf("pick: skipping segment %d: %s", i, reason)
			reasons = append(reasons, reason)
			scan.notes[i] = shortReason(reason)
			continue
		}
		target.index = i
		scan.notes[i] = "not tried"
		scan.targets = append(scan.targets, target)
	}
	if len(scan.targets) == 0 {
		return scan, fmt.Errorf("none of the %d segments is a plausible bag in the bin; first rejection: %s",
			len(objects), reasons[0])
	}
	return scan, nil
}

// segments asks the vision service for its segments, best first, in the
// get_object_point_clouds DoCommand's shape. A service without that DoCommand,
// such as viam:sam3-detector:sam3-segments, is asked through the standard
// GetObjectPointClouds instead, and remembered so later picks skip the
// DoCommand. snapshotID is empty on the standard path, which has no snapshots.
func (p *picker) segments(ctx context.Context) ([]interface{}, string, error) {
	if !p.standardSegments.Load() {
		resp, err := p.vision.DoCommand(ctx, map[string]interface{}{"command": "get_object_point_clouds"})
		var msg interface{}
		if err == nil {
			msg = resp["error"]
		}
		switch {
		case err == nil && msg == nil:
			objects, _ := resp["objects"].([]interface{})
			snapshotID, _ := resp["snapshot_id"].(string)
			return objects, snapshotID, nil
		case isUnsupported(err, msg):
			p.logger.Infof("%s has no get_object_point_clouds DoCommand; using the standard GetObjectPointClouds", p.cfg.visionName)
			p.standardSegments.Store(true)
		case err != nil:
			return nil, "", fmt.Errorf("%s get_object_point_clouds: %w", p.cfg.visionName, err)
		default:
			return nil, "", fmt.Errorf("%s: %v", p.cfg.visionName, msg)
		}
	}
	objs, err := p.vision.GetObjectPointClouds(ctx, p.cfg.cameraName, nil)
	if err != nil {
		return nil, "", fmt.Errorf("%s GetObjectPointClouds: %w", p.cfg.visionName, err)
	}
	objects := make([]interface{}, 0, len(objs))
	for _, o := range objs {
		objects = append(objects, objectSegment(o))
	}
	return objects, "", nil
}

// isUnsupported reports whether a DoCommand reply means the service has no
// get_object_point_clouds command, rather than that the command failed.
func isUnsupported(err error, msg interface{}) bool {
	text := ""
	switch {
	case err != nil:
		if status.Code(err) == codes.Unimplemented {
			return true
		}
		text = err.Error()
	case msg != nil:
		text = fmt.Sprint(msg)
	}
	text = strings.ToLower(text)
	for _, s := range []string{"unknown command", "unsupported command", "not implemented", "unimplemented"} {
		if strings.Contains(text, s) {
			return true
		}
	}
	return false
}

// objectSegment turns a standard point cloud object into the
// get_object_point_clouds segment shape parseSnack reads. Its box comes from
// the points' extent, or from its geometry when it has no points. The standard
// API carries no confidence and, through the Go client, no frame: the segment
// is assumed to be in the world frame, as viam:sam3-detector:sam3-segments
// returns it when it can reach the frame system.
func objectSegment(o *viz.Object) map[string]interface{} {
	seg := map[string]interface{}{"reference_frame": referenceframe.World, "label": ""}
	if o.Geometry != nil {
		seg["label"] = o.Geometry.Label()
	}
	var min, max r3.Vector
	switch {
	case o.PointCloud != nil && o.PointCloud.Size() > 0:
		md := o.PointCloud.MetaData()
		min = r3.Vector{X: md.MinX, Y: md.MinY, Z: md.MinZ}
		max = r3.Vector{X: md.MaxX, Y: md.MaxY, Z: md.MaxZ}
	case o.Geometry != nil:
		center := o.Geometry.Pose().Point()
		dims := o.Geometry.ToProtobuf().GetBox().GetDimsMm()
		half := r3.Vector{X: dims.GetX() / 2, Y: dims.GetY() / 2, Z: dims.GetZ() / 2}
		min, max = center.Sub(half), center.Add(half)
	default:
		return seg
	}
	vec := func(v r3.Vector) map[string]interface{} {
		return map[string]interface{}{"x": v.X, "y": v.Y, "z": v.Z}
	}
	seg["center_mm"] = vec(min.Add(max).Mul(0.5))
	seg["dims_mm"] = vec(max.Sub(min))
	seg["max_mm"] = vec(max)
	return seg
}

// parseSnack returns the target for one sam3 segment, or nil and the reason
// it is not a plausible bag in the bin. A nil bin skips the position check.
func parseSnack(raw interface{}, bin *binBounds) (*snackTarget, string) {
	obj, ok := raw.(map[string]interface{})
	if !ok {
		return nil, fmt.Sprintf("unexpected object %v", raw)
	}
	if frame := fmt.Sprint(obj["reference_frame"]); frame != referenceframe.World {
		return nil, fmt.Sprintf("frame %q is not world; check the camera's frame config", frame)
	}
	center, err := readVec(obj["center_mm"])
	if err != nil {
		return nil, "center_mm: " + err.Error()
	}
	dims, err := readVec(obj["dims_mm"])
	if err != nil {
		return nil, "dims_mm: " + err.Error()
	}
	maxes, err := readVec(obj["max_mm"])
	if err != nil {
		return nil, "max_mm: " + err.Error()
	}
	if bin != nil && !bin.contains(center) {
		return nil, fmt.Sprintf("center (%.0f, %.0f, %.0f) is outside the bin", center.X, center.Y, center.Z)
	}
	if size := math.Max(dims.X, math.Max(dims.Y, dims.Z)); size < minBagSizeMm || size > maxBagSizeMm {
		return nil, fmt.Sprintf("largest side %.0f mm is not bag-sized (%.0f-%.0f mm)", size, minBagSizeMm, maxBagSizeMm)
	}
	confidence, _ := obj["confidence"].(float64)
	return &snackTarget{
		label:      fmt.Sprint(obj["label"]),
		confidence: confidence,
		center:     center,
		topZ:       maxes.Z,
	}, ""
}

func readVec(v interface{}) (r3.Vector, error) {
	m, ok := v.(map[string]interface{})
	if !ok {
		return r3.Vector{}, fmt.Errorf("expected {x, y, z}, got %v", v)
	}
	x, okX := m["x"].(float64)
	y, okY := m["y"].(float64)
	z, okZ := m["z"].(float64)
	if !okX || !okY || !okZ {
		return r3.Vector{}, fmt.Errorf("expected numeric x, y, z, got %v", m)
	}
	return r3.Vector{X: x, Y: y, Z: z}, nil
}

// moveTCP plans and runs a move of the gripper TCP to a world pose, pointing
// down at the given rotation and tilt.
func (p *picker) moveTCP(
	ctx context.Context, desc string, pt r3.Vector, angle graspAngle, constraints *motionplan.Constraints,
	step int, steps *[]interface{},
) error {
	tcp := p.cfg.tcpFrame
	p.logger.Infof("pick step %d: %s, moving %s to (%.0f, %.0f, %.0f) mm, rotation %.0f deg, tilt %.0f deg",
		step, desc, tcp, pt.X, pt.Y, pt.Z, angle.rotationDeg, angle.tiltDeg)
	if _, err := p.motion.Move(ctx, motion.MoveReq{
		ComponentName: tcp,
		Destination:   toolPose(pt, angle, p.cfg.bin),
		Constraints:   constraints,
	}); err != nil {
		return fmt.Errorf("%s: %w", desc, err)
	}
	if err := sleep(ctx, p.cfg.stepDelay); err != nil {
		return err
	}
	*steps = append(*steps, fmt.Sprintf("%s: %s to (%.0f, %.0f, %.0f) rotation %.0f tilt %.0f",
		desc, tcp, pt.X, pt.Y, pt.Z, angle.rotationDeg, angle.tiltDeg))
	return nil
}

// runPick runs one pick. It tries the plausible bags best-first, each at
// every rotation straight down, then tilted where the hover was refused, until
// one can be reached. dryRun stops after finding the bags; hoverOnly stops
// above the first bag it can hover over. Options in cmd override the
// configured settings. Callers hold the run lock (see begin).
func (p *picker) runPick(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
	if p.vision == nil || p.motion == nil {
		return nil, noBagError{fmt.Errorf("pick_snack needs the '%s' vision service and '%s' motion service on the machine",
			p.cfg.visionName, p.cfg.motionName)}
	}
	opts := p.cfg.withOverrides(cmd)
	dryRun, _ := cmd["dry_run"].(bool)
	hoverOnly, _ := cmd["hover_only"].(bool)
	approachMm, graspDepthMm, hoverAboveRimMm, maxBags := opts.approachMm, opts.graspDepthMm, opts.hoverAboveRimMm, opts.maxBags

	steps := []interface{}{}
	step := 0
	next := func() int {
		step++
		return step
	}

	p.statusEvent("", "", map[string]interface{}{
		"target": nil, "attempts": 0, "last_refusal": nil, "snapshot_binary_data_id": nil, "snapshot_error": nil,
	})
	// Look at the bin from the view pose, if one is configured; otherwise
	// segment from wherever the arm is.
	if p.viewPose != nil {
		p.statusEvent("moving_to_view", "moving to "+p.cfg.viewPoseName, nil)
		if err := p.goToViewPose(ctx, next(), &steps); err != nil {
			return nil, err
		}
	}
	p.statusEvent("segmenting", "asking "+p.cfg.visionName+" for snack bags", nil)
	scan, err := p.findSnacks(ctx)
	if err != nil {
		p.statusEvent("no_target", err.Error(), nil)
		p.recordPick(ctx, scan, nil, "failed", nil)
		return nil, noBagError{err}
	}
	targets, total := scan.targets, scan.total
	rejected := total - len(targets)
	if len(targets) > maxBags {
		for _, t := range targets[maxBags:] {
			scan.notes[t.index] = "not tried (max_bags)"
		}
		targets = targets[:maxBags]
	}
	p.statusEvent("targets_found",
		fmt.Sprintf("%d segments, %d plausible; trying the best %d", total, len(scan.targets), len(targets)),
		map[string]interface{}{"candidates": total, "plausible": len(scan.targets), "rejected": rejected, "trying": len(targets)})
	attemptCount := 0
	var chosen *snackTarget
	// fail records the snapshot for an error that ends the pick after the scan.
	fail := func(err error) (map[string]interface{}, error) {
		p.recordPick(ctx, scan, chosen, "error", nil)
		return nil, err
	}

	attempts := []interface{}{}
	result := map[string]interface{}{
		"candidates": total,
		"rejected":   rejected,
		"plausible":  len(targets),
		"dry_run":    dryRun,
		"hover_only": hoverOnly,
	}
	// selectBag records the bag (1 = most confident plausible bag) and
	// grasp angle used in the result.
	selectBag := func(rank int, t *snackTarget, angle graspAngle, hover, grasp r3.Vector) {
		chosen = t
		scan.notes[t.index] = fmt.Sprintf("TARGET bag %d", rank)
		result["bag"] = rank
		result["label"] = t.label
		result["confidence"] = t.confidence
		result["center_mm"] = vec(t.center)
		result["top_z_mm"] = t.topZ
		result["rotation_deg"] = angle.rotationDeg
		result["tilt_deg"] = angle.tiltDeg
		result["hover_mm"] = vec(hover)
		result["grasp_mm"] = vec(grasp)
	}
	finish := func(status string) map[string]interface{} {
		result["pick_snack"] = status
		result["status"] = status
		result["attempts"] = attempts
		result["steps"] = steps
		result["steps_completed"] = step
		p.recordPick(ctx, scan, chosen, status, result)
		return result
	}
	posesFor := func(t *snackTarget) (r3.Vector, r3.Vector) {
		return r3.Vector{X: t.center.X, Y: t.center.Y, Z: hoverHeight(t.topZ, approachMm, hoverAboveRimMm, p.cfg.rimZ)},
			r3.Vector{X: t.center.X, Y: t.center.Y, Z: t.topZ - graspDepthMm}
	}

	if dryRun {
		hover, grasp := posesFor(targets[0])
		selectBag(1, targets[0], straightDownAngles(p.cfg.rotations)[0], hover, grasp)
		return finish("planned"), nil
	}

	if err := p.openGripper(ctx, next(), &steps); err != nil {
		return fail(err)
	}
	for i, t := range targets {
		hover, grasp := posesFor(t)
		p.logger.Infof("pick: trying bag %d of %d, %q (confidence %.2f), center (%.0f, %.0f, %.0f) mm, top z %.0f mm",
			i+1, len(targets), t.label, t.confidence, t.center.X, t.center.Y, t.center.Z, t.topZ)
		angles := straightDownAngles(p.cfg.rotations)
		for k := 0; k < len(angles); k++ {
			angle := angles[k]
			bag := fmt.Sprintf("bag %d (%.2f) at rotation %.0f tilt %.0f", i+1, t.confidence, angle.rotationDeg, angle.tiltDeg)
			// A refused hover or descend is a planning failure: record it and
			// try the next angle or bag. The arm is left at the last pose
			// it reached, and the next move plans from there.
			refused := func(stage string, err error) {
				p.logger.Infof("pick: bag %d rotation %.0f tilt %.0f: %s refused: %v",
					i+1, angle.rotationDeg, angle.tiltDeg, stage, err)
				scan.notes[t.index] = fmt.Sprintf("bag %d: %s refused", i+1, stage)
				scan.failed[t.index] = true
				attemptCount++
				refusal := map[string]interface{}{
					"bag": i + 1, "rotation_deg": angle.rotationDeg, "tilt_deg": angle.tiltDeg,
					"stage": stage, "error": err.Error(),
				}
				p.statusEvent(stage+"_refused", fmt.Sprintf("%s: %s refused: %v", bag, stage, err),
					map[string]interface{}{"attempts": attemptCount, "last_refusal": refusal})
				attempts = append(attempts, map[string]interface{}{
					"bag":          i + 1,
					"confidence":   t.confidence,
					"center_mm":    vec(t.center),
					"rotation_deg": angle.rotationDeg,
					"tilt_deg":     angle.tiltDeg,
					"stage":        stage,
					"error":        err.Error(),
				})
			}
			p.statusEvent("hovering", "moving above "+bag, map[string]interface{}{"target": map[string]interface{}{
				"bag": i + 1, "segment": t.index + 1, "label": t.label, "confidence": t.confidence,
				"center_mm": vec(t.center), "top_z_mm": t.topZ, "rotation_deg": angle.rotationDeg, "tilt_deg": angle.tiltDeg,
			}})
			if err := p.moveTCP(ctx, "hover above snack", hover, angle, nil, next(), &steps); err != nil {
				if ctx.Err() != nil {
					return fail(err)
				}
				refused("hover", err)
				if angle.tiltDeg == 0 && p.cfg.fallbackTiltDeg > 0 {
					angles = append(angles, graspAngle{rotationDeg: angle.rotationDeg, tiltDeg: p.cfg.fallbackTiltDeg})
				}
				continue
			}
			if hoverOnly {
				selectBag(i+1, t, angle, hover, grasp)
				return finish("hovering"), nil
			}
			p.statusEvent("descending", "descending to "+bag, nil)
			if err := p.moveTCP(ctx, "descend to snack", grasp, angle, straightDown, next(), &steps); err != nil {
				if ctx.Err() != nil {
					return fail(err)
				}
				refused("descend", err)
				continue
			}
			// At the bag: from here a failure is not retried.
			selectBag(i+1, t, angle, hover, grasp)
			p.statusEvent("gripping", "closing gripper on "+bag, nil)
			if err := p.closeGripper(ctx, next(), &steps); err != nil {
				return fail(err)
			}
			p.statusEvent("lifting", "lifting "+bag, nil)
			if err := p.moveTCP(ctx, "lift snack", hover, angle, straightDown, next(), &steps); err != nil {
				return fail(err)
			}
			return finish("complete"), nil
		}
	}
	result["error"] = fmt.Sprintf("could not reach any of the %d plausible bags at rotations %v; see attempts",
		len(targets), p.cfg.rotations)
	return finish("failed"), nil
}
