package snackrestocker

import (
	"context"
	"errors"
	"strings"
	"testing"

	"github.com/golang/geo/r3"
	pc "go.viam.com/rdk/pointcloud"
	"go.viam.com/rdk/spatialmath"
	"go.viam.com/rdk/testutils/inject"
	viz "go.viam.com/rdk/vision"
	"google.golang.org/grpc/codes"
	"google.golang.org/grpc/status"
)

// unknownCommand is how viam:sam3-detector:sam3-segments answers the
// get_object_point_clouds DoCommand.
func unknownCommand() map[string]interface{} {
	return map[string]interface{}{"error": "unknown command: get_object_point_clouds"}
}

// cloudBag is a standard point cloud object spanning min to max, in mm.
func cloudBag(t *testing.T, min, max r3.Vector) *viz.Object {
	t.Helper()
	cloud := pc.NewBasicEmpty()
	for _, p := range []r3.Vector{min, max, min.Add(max).Mul(0.5)} {
		if err := cloud.Set(p, pc.NewBasicData()); err != nil {
			t.Fatal(err)
		}
	}
	obj, err := viz.NewObjectWithLabel(cloud, "chip bag", nil)
	if err != nil {
		t.Fatal(err)
	}
	return obj
}

// standardRig is a picker whose vision service only answers the standard
// GetObjectPointClouds. It counts both kinds of call.
type standardRig struct {
	*standaloneRig
	doCalls  int
	stdCalls int
	camera   string
}

func newStandardRig(t *testing.T, conf *PickerConfig, doResp map[string]interface{}, doErr error, objs ...*viz.Object) *standardRig {
	t.Helper()
	rig := &standardRig{standaloneRig: newStandaloneRig(t, conf, nil)}
	v := rig.p.vision.(*inject.VisionService)
	v.DoCommandFunc = func(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
		if cmd["command"] != "get_object_point_clouds" {
			t.Fatalf("unexpected vision command (no render_pick on the standard path): %v", cmd)
		}
		rig.doCalls++
		return doResp, doErr
	}
	v.GetObjectPointCloudsFunc = func(ctx context.Context, cameraName string, extra map[string]interface{}) ([]*viz.Object, error) {
		rig.stdCalls++
		rig.camera = cameraName
		return objs, nil
	}
	return rig
}

// A bag spanning (200..300, -480..-400, 40..100): center (250, -440, 70), top 100.
func standardBag(t *testing.T) *viz.Object {
	return cloudBag(t, r3.Vector{X: 200, Y: -480, Z: 40}, r3.Vector{X: 300, Y: -400, Z: 100})
}

func TestPickUsesStandardPointCloudsWhenDoCommandIsUnknown(t *testing.T) {
	conf := newRobotConfig()
	conf.Camera = "camera-forehead"
	rig := newStandardRig(t, conf, unknownCommand(), nil, standardBag(t))
	resp, err := rig.p.DoCommand(context.Background(), map[string]interface{}{"pick": true, "dry_run": true})
	if err != nil {
		t.Fatal(err)
	}
	if resp["status"] != "planned" || resp["candidates"] != 1 || resp["label"] != "chip bag" {
		t.Fatalf("dry run: %v", resp)
	}
	center := resp["center_mm"].(map[string]interface{})
	hover := resp["hover_mm"].(map[string]interface{})
	if center["x"] != 250.0 || center["y"] != -440.0 || center["z"] != 70.0 || hover["z"] != 100+defaultApproachMm {
		t.Fatalf("center=%v hover=%v", center, hover)
	}
	if rig.camera != "camera-forehead" {
		t.Fatalf("camera %q, want the camera attribute", rig.camera)
	}
	if _, ok := resp["snapshot_error"]; ok {
		t.Fatalf("the standard path has no snapshot to render: %v", resp)
	}

	// Later picks skip the DoCommand.
	rig.p.DoCommand(context.Background(), map[string]interface{}{"pick": true, "dry_run": true})
	if rig.doCalls != 1 || rig.stdCalls != 2 {
		t.Fatalf("DoCommand calls %d (want 1), standard calls %d (want 2)", rig.doCalls, rig.stdCalls)
	}
}

func TestPickWithStandardPointCloudsGrabs(t *testing.T) {
	rig := newStandardRig(t, newRobotConfig(), unknownCommand(), nil, standardBag(t))
	resp, _ := rig.p.DoCommand(context.Background(), map[string]interface{}{"pick": true})
	if resp["status"] != "complete" {
		t.Fatalf("pick: %v", resp)
	}
	want := []r3.Vector{{X: 250, Y: -440, Z: 220}, {X: 250, Y: -440, Z: 80}, {X: 250, Y: -440, Z: 220}}
	if len(rig.moves) != 3 {
		t.Fatalf("moves: %v", rig.moves)
	}
	for i := range want {
		if rig.moves[i] != want[i] {
			t.Fatalf("move %d: got %v want %v", i, rig.moves[i], want[i])
		}
	}
}

func TestStandardPointCloudsUnimplementedErrorFallsBack(t *testing.T) {
	err := status.Error(codes.Unimplemented, "method DoCommand not implemented")
	rig := newStandardRig(t, newRobotConfig(), nil, err, standardBag(t))
	resp, _ := rig.p.DoCommand(context.Background(), map[string]interface{}{"pick": true, "dry_run": true})
	if resp["status"] != "planned" || rig.stdCalls != 1 {
		t.Fatalf("should fall back on Unimplemented: %v", resp)
	}
}

func TestRealDoCommandErrorDoesNotFallBack(t *testing.T) {
	rig := newStandardRig(t, newRobotConfig(), map[string]interface{}{"error": "camera drawer-cam is unavailable"}, nil, standardBag(t))
	resp, _ := rig.p.DoCommand(context.Background(), map[string]interface{}{"pick": true, "dry_run": true})
	if resp["status"] != "failed" || !strings.Contains(resp["error"].(string), "camera drawer-cam is unavailable") || rig.stdCalls != 0 {
		t.Fatalf("a failed command is not a missing one: %v std=%d", resp, rig.stdCalls)
	}
	rig = newStandardRig(t, newRobotConfig(), nil, errors.New("connection reset"), standardBag(t))
	resp, _ = rig.p.DoCommand(context.Background(), map[string]interface{}{"pick": true, "dry_run": true})
	if resp["status"] != "failed" || rig.stdCalls != 0 {
		t.Fatalf("a transport error is not a missing command: %v std=%d", resp, rig.stdCalls)
	}
}

func TestStandardPointCloudsWithNoBags(t *testing.T) {
	rig := newStandardRig(t, newRobotConfig(), unknownCommand(), nil)
	resp, _ := rig.p.DoCommand(context.Background(), map[string]interface{}{"pick": true, "dry_run": true})
	if resp["status"] != "failed" || resp["error"] != "no snack bags found" {
		t.Fatalf("no objects: %v", resp)
	}
}

func TestStandardPointCloudsPlausibilityStillApplies(t *testing.T) {
	huge := cloudBag(t, r3.Vector{X: 0, Y: 0, Z: 0}, r3.Vector{X: 900, Y: 100, Z: 100})
	rig := newStandardRig(t, newRobotConfig(), unknownCommand(), nil, huge, standardBag(t))
	resp, _ := rig.p.DoCommand(context.Background(), map[string]interface{}{"pick": true, "dry_run": true})
	if resp["status"] != "planned" || resp["rejected"] != 1 || resp["bag"] != 1 {
		t.Fatalf("the 900 mm segment should be skipped: %v", resp)
	}
}

func TestObjectSegmentFromGeometryOnly(t *testing.T) {
	box, err := spatialmath.NewBox(spatialmath.NewPoseFromPoint(r3.Vector{X: 250, Y: -440, Z: 70}), r3.Vector{X: 100, Y: 80, Z: 60}, "chip bag")
	if err != nil {
		t.Fatal(err)
	}
	seg := objectSegment(&viz.Object{PointCloud: pc.NewBasicEmpty(), Geometry: box})
	target, reason := parseSnack(seg, nil)
	if target == nil {
		t.Fatalf("rejected: %s (%v)", reason, seg)
	}
	if target.center != (r3.Vector{X: 250, Y: -440, Z: 70}) || target.topZ != 100 || target.label != "chip bag" {
		t.Fatalf("target: %+v", target)
	}
	if target, _ := parseSnack(objectSegment(&viz.Object{}), nil); target != nil {
		t.Fatal("an object with no points or geometry should be rejected")
	}
}

func TestIsUnsupported(t *testing.T) {
	yes := []struct {
		err error
		msg interface{}
	}{
		{nil, "unknown command: get_object_point_clouds"},
		{nil, "Unsupported command"},
		{errors.New("DoCommand not implemented"), nil},
		{status.Error(codes.Unimplemented, "nope"), nil},
	}
	for _, c := range yes {
		if !isUnsupported(c.err, c.msg) {
			t.Fatalf("isUnsupported(%v, %v) = false", c.err, c.msg)
		}
	}
	if isUnsupported(nil, "camera unavailable") || isUnsupported(errors.New("deadline exceeded"), nil) || isUnsupported(nil, nil) {
		t.Fatal("real failures are not unsupported commands")
	}
}
