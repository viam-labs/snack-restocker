# Model viam:snack-restocker:picker

Generic service that picks one snack bag out of a bin: it asks a segmenting vision service (such as `viam:sam3-vision`) for the bags it sees, grabs the best one it can reach from above, and lifts it. **This moves the arm.**

It needs only a gripper, the vision service, a motion service and the gripper's tool frame. Every robot-specific value is an attribute, so moving to another robot is a config change.

It has two modes:

- **Vision** (default): segment the bin, pick the best bag it can reach.
- **Fixed**: replay three saved poses (find, reach, lift) with no vision. This only grabs a bag if one is where the reach pose was taught.

With `fallback_to_fixed`, a vision pick that finds no bag it can reach runs the fixed pick instead, so a restock keeps going when SAM3 is down. See [The vision pick](#the-vision-pick) for how bags are chosen and approached.

## Configuration

```json
{
  "name": "picker",
  "api": "rdk:service:generic",
  "model": "viam:snack-restocker:picker",
  "attributes": {
    "gripper": "right-gripper",
    "vision": "sam3-vision",
    "tcp_frame": "right-gripper-tcp",
    "rim_z_mm": 360
  }
}
```

### Attributes

| Name | Type | Inclusion | Default | Description |
|------|------|-----------|---------|-------------|
| `gripper` | string | Required | | Gripper component to open and close. |
| `mode` | string | Optional | `vision` | `vision` or `fixed`. A call's `mode` overrides it. |
| `fixed_pick_poses` | list of 3 strings | For `fixed` mode or `fallback_to_fixed` | none | [`erh:vmodutils:arm-position-saver`](https://app.viam.com/module/erh/vmodutils) switches for the fixed pick, in order: find (open the gripper here), reach (close it here), lift. |
| `fallback_to_fixed` | bool | Optional | `false` | Run the fixed pick when a vision pick finds no bag it can reach. See [Fallback](#fallback). |
| `vision` | string | Required unless `mode` is `fixed` | | Vision service that returns the bags' point clouds. See [Vision services](#vision-services). |
| `camera` | string | Optional | `""` | Camera name passed to the vision service's standard `GetObjectPointClouds`. Only used when the service has no `get_object_point_clouds` DoCommand; set it to the service's own camera, such as `camera-forehead`. |
| `tcp_frame` | string | Required with `vision` | | Frame the motion planner moves onto the bag: the gripper's tool center point. |
| `motion` | string | Optional | `builtin` | Motion service. |
| `view_pose` | string | Optional | none | An [`erh:vmodutils:arm-position-saver`](https://app.viam.com/module/erh/vmodutils) switch to go to (`SetPosition(2)`) before segmenting. Unset: segment from wherever the arm is. |
| `rim_z_mm` | number | Optional | none | World z of the bin rim. When set, the hover point is capped at `hover_above_rim_mm` above it (but always at least 30 mm above the bag), because a high hover far from the arm base may have no straight-down IK solution. Unset: no cap. |
| `bin_bounds_mm` | object | Optional | none | `{"min": {"x", "y", "z"}, "max": {"x", "y", "z"}}` in world mm. Segments whose center is outside it are skipped as bad depth readings, and a tilted hover leans the wrist toward its center. Unset: no position check, and a tilt leans away from the world origin. |
| `hover_above_rim_mm` | number | Optional | `50` | Highest hover point above `rim_z_mm`. |
| `approach_mm` | number | Optional | `120` | Hover height above the top of the bag. |
| `grasp_depth_mm` | number | Optional | `20` | How far below the top of the bag the gripper closes. |
| `max_bags` | integer | Optional | `3` | Plausible bags to try before giving up. |
| `gripper_rotations_deg` | list of numbers | Optional | `[0, 90]` | Gripper rotations about the vertical to try for each bag, in order. |
| `hover_fallback_tilt_deg` | number | Optional | `15` | Tilt off vertical retried for a rotation whose straight-down hover was refused. `0` disables it. |
| `gripper_open_command` | object | Optional | unset | Gripper `DoCommand` to open, such as `{"set": 850}` for the xArm gripper. Unset: the standard `Open` call. |
| `gripper_close_command` | object | Optional | unset | Gripper `DoCommand` to close on the bag, such as `{"set": 30}`. Unset: the standard `Grab` call. |
| `step_delay_ms` | number | Optional | `1000` | Pause after every move and gripper command. |

Segments must also be in the `world` frame and have a largest side of 40 to 400 mm.

## Vision services

The picker works with two kinds of vision service:

- **One with a `get_object_point_clouds` DoCommand**, such as `viam:sam3-vision:sam3-segments`, which answers `{"objects": [...], "snapshot_id": "..."}`, best first, each with a `confidence` and a `reference_frame`. Segments outside the `world` frame are skipped. This is the only kind that gives per-pick snapshots, through its `render_pick` DoCommand.
- **Any service with the standard `GetObjectPointClouds`**, such as `viam:sam3-detector:sam3-segments`. The picker switches to it the first time the DoCommand comes back as unknown or unimplemented, and uses it for every later pick. Each object's center, size and top come from the extent of its points, or from its box when it has no points.

On the standard path:

- **No confidence:** bags are tried in the order the service returns them, and `confidence` is `0`.
- **No frame check:** the Go client drops the objects' reference frame, so the picker assumes the `world` frame. `viam:sam3-detector:sam3-segments` returns world-frame clouds when it can reach the machine's frame system, and camera-frame clouds (with only a warning in its logs) when it can't. Check `center_mm` in a dry run before any move, and set `bin_bounds_mm` so a cloud in the wrong frame is skipped instead of picked.
- **No snapshots.**

## Fixed pick and fallback

For the xArm station:

```json
{
  "gripper": "gripper",
  "vision": "sam3-vision",
  "tcp_frame": "gripper-tcp",
  "view_pose": "restock-1-find",
  "rim_z_mm": 360,
  "gripper_open_command": {"set": 850},
  "gripper_close_command": {"set": 30},
  "fixed_pick_poses": ["restock-1-find", "restock-2-reach-snack", "restock-3-lift-snack"],
  "fallback_to_fixed": true
}
```

The fixed pick: go to the find pose and open the gripper, go to the reach pose and close it, go to the lift pose. It uses the same gripper settings as the vision pick. A machine with no vision at all can run the picker in fixed mode with just `gripper`, `"mode": "fixed"` and `fixed_pick_poses`.

### Fallback

With `fallback_to_fixed`, the fixed pick runs after a vision pick that never reached a bag:

- the vision service returned an error or no plausible bag, or
- every hover or descend toward every bag was refused.

It does **not** fall back when:

- the pick succeeded, or was a `dry_run` / `hover_only`
- the gripper or lift failed at a bag (the arm may be holding something)
- the pick was stopped

The result is the fixed pick's, with `"fallback": true` and `fallback_from` (the vision pick's `error`, `attempts` and `candidates`). Status shows a `fallback_fixed` phase and `fallback_reason`.

A fixed pick that misses still reports `complete`, with an empty gripper. Check `fallback` / `mode` in the result if you need to tell blind picks apart.

## DoCommand

### `pick`

Find a bag, grab it and lift it. `pick_snack` is an alias, kept so existing callers work.

```json
{ "pick": true }
```

Per-call options override the attributes for that call only:

| Field | Description |
|-------|-------------|
| `mode` | `vision` or `fixed`, for this call only. |
| `fallback_to_fixed` | `true` / `false`, for this call only. |
| `dry_run` | Vision: find the bags but don't open the gripper or move toward a bag; returns the poses for the best bag. Fixed: don't move. |
| `hover_only` | Vision: stop at the first hover point it can reach, with the gripper open. Fixed: stop at the find pose with the gripper open. |
| `approach_mm`, `grasp_depth_mm`, `hover_above_rim_mm`, `max_bags` | Same as the attributes. |

Test in this order: `dry_run`, then `hover_only`, then a full pick.

#### The vision pick

1. Go to `view_pose`, if set, so the camera sees the bin.
2. Ask the vision service for point clouds, which come back highest confidence first, and keep the ones that are plausible bags in the bin: in the `world` frame, center inside `bin_bounds_mm` (if set), largest side 40 to 400 mm. Segments that fail come from bad depth readings, such as far-away background pixels inside a mask; they are skipped and counted in `rejected`. If none pass, the pick fails (or falls back) without moving toward a bag.
3. Open the gripper.
4. For each plausible bag, most confident first (up to `max_bags`), and for each rotation in `gripper_rotations_deg`:
   1. Move `tcp_frame`, pointing straight down, to the hover point: `approach_mm` above the top of the bag, but no higher than `hover_above_rim_mm` above `rim_z_mm`, and always at least 30 mm above the bag.
   2. Descend in a straight line to `grasp_depth_mm` below the top of the bag.

   If the motion planner refuses the hover or the descend, for example because the open claws would hit a bin wall, the refusal is recorded in `attempts` and it tries the next rotation, then the next bag. After every rotation straight down, each rotation whose **hover** was refused is retried tilted `hover_fallback_tilt_deg` off vertical, leaning the wrist toward the bin center. A refused descend is never retried tilted.
5. Once at a bag: close the gripper, then lift straight back up to the hover point. A failure here is not retried, and never falls back.

The arm stays at the hover point holding the bag.

#### Results

A vision pick that succeeds:

```json
{
  "status": "complete",
  "pick_snack": "complete",
  "bag": 1,
  "label": "snack bag",
  "confidence": 0.93,
  "rotation_deg": 90,
  "tilt_deg": 0,
  "candidates": 27,
  "rejected": 4,
  "plausible": 3,
  "center_mm": { "x": 121, "y": -419, "z": 181 },
  "top_z_mm": 264,
  "hover_mm": { "x": 121, "y": -419, "z": 384 },
  "grasp_mm": { "x": 121, "y": -419, "z": 244 },
  "attempts": [
    { "bag": 1, "confidence": 0.93, "center_mm": { "x": 121, "y": -419, "z": 181 },
      "rotation_deg": 0, "tilt_deg": 0, "stage": "descend", "error": "descend to snack: ... violation between bin:bin-left and gripper:claws ..." }
  ],
  "steps": ["..."],
  "steps_completed": 8
}
```

- `bag` is the rank of the bag grabbed among the plausible bags (1 = most confident). `rotation_deg` and `tilt_deg` are the gripper rotation and tilt it used.
- `candidates` is the number of segments, `rejected` how many failed the plausibility checks, and `plausible` how many bags it would try (at most `max_bags`).
- `attempts` lists every refused hover or descend.

A fixed pick returns `status`, `pick_snack`, `mode: "fixed"`, `poses`, `steps` and `steps_completed`.

The outcome is under both `status` and `pick_snack`: `planned` (dry run), `hovering` (`hover_only`), `complete` or `failed`. A failed pick is reported in the result as `{"status": "failed", "pick_snack": "failed", "error": "<reason>"}`, with `attempts` when it got as far as trying bags, not as an error. The gripper is left open at the last pose reached.

A `pick` sent while another is running fails with an error and does not disturb the running pick.

### `status`

Live status of the current or last pick, with its event history. `get_pick_status` is an alias. It answers while a pick is still moving the arm, so you can poll it to see the target before the arm reaches it and each refused move as it happens.

```json
{ "status": true }
```

```json
{
  "run": 3,
  "command": "pick",
  "running": true,
  "phase": "hovering",
  "message": "moving above bag 2 (0.95) at rotation 0 tilt 0",
  "seconds_in_phase": 1.4,
  "candidates": 28, "plausible": 22, "rejected": 6, "trying": 3,
  "target": { "bag": 2, "segment": 2, "confidence": 0.95, "center_mm": { "x": 250, "y": -314, "z": 157 }, "top_z_mm": 190, "rotation_deg": 0, "tilt_deg": 0, "label": "snack bag" },
  "attempts": 2,
  "last_refusal": { "bag": 1, "rotation_deg": 90, "tilt_deg": 0, "stage": "hover", "error": "..." },
  "events": [{ "at": "2026-11-19T19:02:11.4Z", "phase": "moving_to_view", "message": "moving to restock-1-find" }, "..."]
}
```

Vision pick phases, in order: `moving_to_view` (only with `view_pose`), `segmenting`, `targets_found` (or `no_target`), then per try `hovering`, `descending`, `hover_refused` / `descend_refused`, `gripping`, `lifting`. A fixed pick's are `fixed_find`, `fixed_reach`, `gripping` and `lifting`, and a fallback adds `fallback_fixed` (with `fallback_reason`) before them. The run ends in its final status (`complete`, `planned`, `hovering`, `failed`) with `running: false`, and the snapshot fields (`snapshot_binary_data_id` or `snapshot_error`) once uploaded. `events` keeps the last 50 phase changes. A new run replaces the previous one's status.

### `stop`

Cancel a running pick. The pick ends with `status: "failed"` and an `error` starting with `stopped:`; the arm is left where it was.

```json
{ "stop": true }
```

Returns `{"stop": true, "stopped": true}`, or `"stopped": false` if no pick was running.

## Following a pick

Point a [`viam:snack-restocker:pick-status`](README.md#pick-status-sensor) sensor at it with `{"picker": "picker"}`.

After each vision pick, the picker asks the vision service to `render_pick` the bags it saw, with the one it grabbed highlighted, and uploads the image to Viam data tagged `pick_snack` and `pick_snack_<status>`, under this service's name. A failed upload is reported as `snapshot_error` and never fails the pick.
