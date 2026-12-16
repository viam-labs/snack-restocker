# Model viam:snack-restocker:picker

Generic service that picks one snack bag out of a bin: it asks a segmenting vision service (such as `viam:sam3-vision`) for the bags it sees, grabs the best one it can reach from above, and lifts it. **This moves the arm.**

It needs only a gripper, the vision service, a motion service and the gripper's tool frame. Every robot-specific value is an attribute, so moving to another robot is a config change.

It has two modes:

- **Vision** (default): segment the bin, pick the best bag it can reach.
- **Fixed**: replay three saved poses (find, reach, lift) with no vision. This only grabs a bag if one is where the reach pose was taught.

With `fallback_to_fixed`, a vision pick that finds no bag it can reach runs the fixed pick instead, so a restock keeps going when SAM3 is down. It runs the same pick as the `restocker` model's `pick_snack`; see [`pick_snack`](README.md#pick_snack) for the full description of how bags are chosen and approached.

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
| `vision` | string | Required unless `mode` is `fixed` | | Vision service that answers `DoCommand({"command": "get_object_point_clouds"})` with `{"objects": [...], "snapshot_id": "..."}`, best first. |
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

The `restocker` model's built-in picker uses the xArm station's values: `gripper`, `sam3-vision`, `builtin`, `gripper-tcp`, view pose `restock-1-find`, `rim_z_mm` 360, the `bin` obstacle's footprint as `bin_bounds_mm`, and `{"set": 850}` / `{"set": 30}`.

## Fixed pick and fallback

For the xArm station, with the poses the old restocker used:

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

A fixed pick returns `status`, `pick_snack`, `mode: "fixed"`, `poses`, `steps` and `steps_completed`. A vision pick's result has the same fields as the restocker's `pick_snack` (`bag`, `label`, `confidence`, `center_mm`, `hover_mm`, `grasp_mm`, `attempts`, `steps`, …), and the outcome under both `status` and `pick_snack`: `planned`, `hovering`, `complete` or `failed`. A failed pick is reported in the result, not as an error.

A `pick` sent while another is running fails with an error and does not disturb the running pick.

### `status`

Live status of the current or last pick, with its event history. `get_pick_status` is an alias. Same shape as the restocker's [`get_pick_status`](README.md#get_pick_status), except that `moving_to_view` only appears when `view_pose` is set. A fixed pick's phases are `fixed_find`, `fixed_reach`, `gripping` and `lifting`, and a fallback adds `fallback_fixed` before them.

```json
{ "status": true }
```

### `stop`

Cancel a running pick. The pick ends with `status: "failed"` and an `error` starting with `stopped:`; the arm is left where it was.

```json
{ "stop": true }
```

Returns `{"stop": true, "stopped": true}`, or `"stopped": false` if no pick was running.

## Following a pick

Point a `viam:snack-restocker:pick-status` sensor at it with `{"picker": "picker"}`.

Per-pick snapshots are uploaded to Viam data exactly as for the restocker: tagged `pick_snack` and `pick_snack_<status>`, under this service's name.
