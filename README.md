# Module snack-restocker

Snack restocking skills for a Viam arm. The module picks a snack bag out of a bin; the restock coordinator in [drawer-slot-detection](https://github.com/10zingpd/drawer-slot-detection) opens the drawer, places each bag and closes the drawer, calling this module's picker for every pick.

## Models

This module provides the following models:

- [`viam:snack-restocker:picker`](viam_snack-restocker_picker.md) - Generic service that picks one snack bag from a bin with a segmenting vision service. It needs only a gripper, the vision service, a motion service and a tool frame; every robot-specific value is an attribute. It can also run a fixed-pose pick with no vision, on its own or as a fallback when the vision pick finds no reachable bag.
- [`viam:snack-restocker:pick-status`](#pick-status-sensor) - Sensor whose readings are a picker's live pick status.

The `restocker` model (`restock`, `restock_fixture`, `pick_and_place` and its state machine) was removed. Its last version is tagged [`legacy-restocker`](https://github.com/viam-labs/snack-restocker/tree/legacy-restocker). Its fixed-pose pick lives on as the picker's `fixed` mode.

## Picker quick start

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

Then send `{"pick": true, "dry_run": true}`, then `{"pick": true, "hover_only": true}`, then `{"pick": true}`. See [the picker's page](viam_snack-restocker_picker.md) for every attribute and the `status` and `stop` commands.

## `pick-status` sensor

To see the status in the CONTROL tab, capture it to data, or set triggers on it, add a sensor that reads it:

```json
{
  "name": "pick-status",
  "api": "rdk:component:sensor",
  "model": "viam:snack-restocker:pick-status",
  "attributes": { "picker": "picker" }
}
```

`picker` names the picker service. `restocker` is accepted as an older name for the same attribute, so existing configs still load; set one or the other.

`Readings` returns the picker's [`status`](viam_snack-restocker_picker.md#status) without `events`, so each captured reading stays small. Configure data capture on its `Readings` (for example at 2 Hz) to keep a history of every pick in DATA.
