# Camera intrinsics

Each file here holds the intrinsics for one physical camera. Files are grouped
by team, and each is named after the camera's USB serial number:
`<team>/<serial>.json`, for example `2073/arducam1.json`. Keeping each team's
cameras in its own directory means one team's files can never be picked up by
another team's robot, even if two cameras happen to report the same serial.

At startup, `vision_constants_sender` reads the serial number of the camera
plugged into each placement's port (see [`../placements`](../placements/README.md)),
and looks for `<team>/<serial>.json`, where `<team>` is the `team` of the
robot's entry in `constants.jinja2.json`. **These intrinsics are only used if a
camera with exactly that serial number is found on a robot of that team.** If
no file matches, that camera falls back to the default intrinsics of an ideal,
distortion-free camera, and a warning is logged. Intrinsics files don't refer
to any robot or camera number, so a calibrated camera keeps its calibration
wherever it's plugged in on that team's robots.

The build requires every directory here to be named after a team that has a
robot in `constants.jinja2.json`.

If two team numbers share the same physical cameras (for example a practice
team number), make the second team's directory a symlink to the first rather
than copying the files, so there is only one copy to keep up to date.

These files are deployed to `/home/pi/bin/intrinsics/<team>/` on the robot
(`--intrinsics_dir` of `vision_constants_sender` points at
`/home/pi/bin/intrinsics`).

## Getting a camera's serial number

On the robot, with the camera plugged into the port for camera number `N`
(`/dev/videoa` for 0, `/dev/videob` for 1, and so on):

```
$ udevadm info --query=property --name=/dev/videoa | grep ID_SERIAL_SHORT
ID_SERIAL_SHORT=SN0042
```

Or read it straight from sysfs, which is what `vision_constants_sender` does:

```
$ cat /sys/class/video4linux/$(basename $(readlink -f /dev/videoa))/device/../serial
SN0042
```

`lsusb -v` also prints it as `iSerial` for each USB device. You can also check
the `vision_constants_sender` log after deploying. It logs the serial it found
for every placement, and whether it found intrinsics for it:

```
$ journalctl -u aos -b --no-pager | grep -i serial
```

Any character other than `A-Z`, `a-z`, `0-9`, `.`, `_`, and `-` is replaced
with `_` (the same as udev's `ID_SERIAL_SHORT`), so a serial of `SN 0042`
becomes `<team>/SN_0042.json`.

Some cheap USB cameras report no serial number, or the same serial number on
every unit. Check that each of your cameras reports a distinct serial before
relying on this. A camera with no serial always gets the default intrinsics.
If yours aren't unique, see below.

## If your cameras don't have unique serial numbers

Intrinsics are matched to a camera only by its serial number, so two cameras
with the same serial (or no serial) can't each get their own intrinsics this
way. To fix that:

1. **Set the serial numbers with the manufacturer's tool, if there is one.**
   Some manufacturers provide a utility for writing a serial number into the
   camera's firmware. For Arducam UVC cameras, see the
   [UVC Camera Configuration Guide](https://docs.arducam.com/UVC-Camera/UVC-Camera-Configuration-Guide/).
   Give each camera a distinct serial, label the camera with it, confirm the new
   serial shows up as described above, and name its intrinsics file after it.

2. **Otherwise, fall back to listing that camera under `calibration`.** The
   old style still works: put the camera's intrinsics and extrinsics together
   in a single file in `frc/vision/constants/` and include it in the robot's
   `calibration` list in
   [`constants.jinja2.json`](../../templates/constants.jinja2.json), instead of
   using a placement. See
   [Setting up constants for a new robot](../../README.md#setting-up-constants-for-a-new-robot)
   for that file's format. A `calibration` entry doesn't depend on the serial
   number, but its intrinsics are tied to the port rather than the camera, so
   if you swap or move that camera you have to update the file by hand.

   A robot can mix the two, so only the cameras without a unique serial need
   to use `calibration`. Each camera number can only appear once across the
   `calibration` and `placement` lists.

## File format

Each file is parsed as a `CameraIntrinsics` (see
[`calibration.fbs`](../../calibration.fbs)). The build rejects unknown fields,
so leave out extrinsics, team numbers, and camera numbers:

```
{
  "intrinsics": [fx, 0, cx, 0, fy, cy, 0, 0, 1],
  "dist_coeffs": [k1, k2, p1, p2, k3],
  "camera_id": "26-01",
  "calibration_timestamp": 1735000000000000000,
  "reprojection_error": 0.25
}
```

| Field                   | Required | Meaning |
|-------------------------|----------|---------|
| `intrinsics`            | yes      | Row-major 3x3 OpenCV camera matrix. |
| `dist_coeffs`           | yes      | OpenCV distortion coefficients (5, 8, or 14 values). |
| `camera_id`             | no       | Our `YY-NN` label for the camera, if it has one. |
| `calibration_timestamp` | no       | When the calibration was taken (realtime clock, ns). |
| `reprojection_error`    | no       | Reprojection error from the calibration. |

To make one from `intrinsics_calibration` output, copy its `intrinsics`,
`dist_coeffs`, `camera_id`, `calibration_timestamp`, and `reprojection_error`
into a new file named after the camera's serial, in your team's directory. The
intrinsics must be calibrated at the resolution in the robot's
`default_camera_stream_settings`.
