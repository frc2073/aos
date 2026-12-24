# Camera placements

A **placement** is where a camera sits on a robot: the camera's extrinsics
(its pose relative to the robot) together with its **camera number**. The
camera number decides which port the camera must be plugged into, because
camera number `N` is read by `camera_readerN` from that port's video device
(`/dev/videoa` for 0, `/dev/videob` for 1, and so on), and publishes on
`/cameraN`. If you move a camera to another port, it takes on that port's
placement.

A placement says nothing about the camera itself. Intrinsics (focal length,
distortion) belong to the physical camera, not where it's mounted, so they
live in [`../intrinsics`](../intrinsics/README.md), keyed by the camera's
serial number. That way you can swap a camera for a different one, or move a
calibrated camera to another robot of the same team, without editing anything
here.

Placements are grouped by team: `placements/<team>/<name>.json`, for example
`placements/2073/alphabot_left.json`. That keeps one team's configurations
from being mixed up with another's.

## What goes in a placement file

One JSON file per camera position, parsed as a `CameraPlacement` (see
[`calibration.fbs`](../../calibration.fbs)):

| Field               | Required | Meaning |
|---------------------|----------|---------|
| `team_number`       | yes      | Team number of the robot. Must match the `team` of the robot entry that uses it, and the directory the file is in. |
| `camera_number`     | yes      | `0`-`3`: `N` in `/cameraN`, which sets the expected port. |
| `fixed_extrinsics`  | yes      | Row-major 4x4 camera-to-robot transform, in meters: `{"data": [16 values]}`. |
| `turret_extrinsics` | no       | For turret-mounted cameras only. Same meaning as in `CameraCalibration`. |
| `node_name`         | no       | Compute node the camera is on. Defaults to the node running `vision_constants_sender` (`orin`). |

Don't put intrinsics, distortion coefficients, or camera IDs here. The build
rejects unknown fields.

Example, `frc/vision/constants/placements/9999/newbot_front_left.json`:

```
{
  "team_number": 9999,
  "camera_number": 0,
  "fixed_extrinsics": {
    "data": [
       0.0,  0.0, 1.0, 0.30,
      -1.0,  0.0, 0.0, 0.25,
       0.0, -1.0, 0.0, 0.20,
       0.0,  0.0, 0.0, 1.0
    ]
  }
}
```

See the top-level [vision README](../../README.md#setting-up-constants-for-a-new-robot)
for getting `fixed_extrinsics` out of Onshape.

## Using placements

In [`constants.jinja2.json`](../../templates/constants.jinja2.json), list a
robot's placements under `placement` instead of `calibration`:

```
{
  "team": 9999,
  "robot_name": "newbot",
  "data": {
    "placement": [
      {% include 'frc/vision/constants/placements/9999/newbot_front_left.json' %},
      {% include 'frc/vision/constants/placements/9999/newbot_front_right.json' %}
    ],
    "default_camera_stream_settings": { ... }
  }
}
```

When `vision_constants_sender` starts, it turns each placement into a full
`CameraCalibration` in the `/constants` message, so everything downstream
keeps reading `calibration` as before. For each placement it:

1. Reads the USB serial number of the camera plugged into that camera number's
   port.
2. Uses `intrinsics/<team>/<serial>.json` if it exists, where `<team>` is the
   robot entry's `team`.
3. Otherwise, it falls back to an ideal, distortion-free camera: principal
   point at the image center, a nominal focal length of 0.75x the image width,
   and zero distortion, using `image_width` and `image_height` from
   `default_camera_stream_settings`. It logs a warning. That is good enough to
   bring a robot up, but calibrate the camera before relying on its poses.

The published `/constants` message only contains the resulting `calibration`
entries, not the placements themselves. The serial and camera ID that were
used end up in each calibration (`camera_serial`, `camera_id`), so they are in
the logs too.

A robot can use `calibration` and `placement` together, for example while
migrating one camera at a time. Every camera number may only appear once
across both lists. The build checks this, plus each placement's team number,
camera number range, and extrinsics.
