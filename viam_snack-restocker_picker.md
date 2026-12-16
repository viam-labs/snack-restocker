# Model viam:snack-restocker:picker

Generic service that picks one snack bag out of a bin: it asks a segmenting vision service (such as `viam:sam3-vision`) for the bags it sees, grabs the best one it can reach from above, and lifts it. **This moves the arm.**

It needs only a gripper, the vision service, a motion service and the gripper's tool frame. Every robot-specific value is an attribute, so moving to another robot is a config change. It runs the same pick as the `restocker` model's `pick_snack`; see [`pick_snack`](README.md#pick_snack) for the full description of how bags are chosen and approached.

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
| `vision` | string | Required | | Vision service that answers `DoCommand({"command": "get_object_point_clouds"})` with `{"objects": [...], "snapshot_id": "..."}`, best first. |
| `tcp_frame` | string | Required | | Frame the motion planner moves onto the bag: the gripper's tool center point. |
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

## DoCommand

### `pick`

Find a bag, grab it and lift it. `pick_snack` is an alias, kept so existing callers work.

```json
{ "pick": true }
```

Per-call options override the attributes for that call only:

| Field | Description |
|-------|-------------|
| `dry_run` | Find the bags but don't open the gripper or move toward a bag. Returns the poses for the best bag. |
| `hover_only` | Stop at the first hover point it can reach, with the gripper open. |
| `approach_mm`, `grasp_depth_mm`, `hover_above_rim_mm`, `max_bags` | Same as the attributes. |

The result has the same fields as the restocker's `pick_snack` (`bag`, `label`, `confidence`, `center_mm`, `hover_mm`, `grasp_mm`, `attempts`, `steps`, …), and the outcome under both `status` and `pick_snack`: `planned`, `hovering`, `complete` or `failed`. A failed pick is reported in the result, not as an error.

A `pick` sent while another is running fails with an error and does not disturb the running pick.

### `status`

Live status of the current or last pick, with its event history. `get_pick_status` is an alias. Same shape as the restocker's [`get_pick_status`](README.md#get_pick_status), except that `moving_to_view` only appears when `view_pose` is set.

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
