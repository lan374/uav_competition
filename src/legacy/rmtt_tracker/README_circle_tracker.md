# Ring tracking with a bottom-mounted nwpu QR code

Start the real-drone driver separately, then run:

```bash
source /opt/ros/noetic/setup.bash
source ~/my_project/tt_ws/devel_isolated/setup.bash
roslaunch rmtt_tracker rmtt_circle_tracker.launch
```

The node uses the drone's `image_raw` and `camera_info`, decodes an ordinary QR
whose content is exactly `nwpu`, and publishes `cmd_vel` and `circle_msg` under
`drone_name`. It does not start AprilTag detection, take off, or land.
Only one controller should publish to the same velocity topic at a time.
The supplied `qrcode.py` is a standalone USB-camera demo and is not needed.

## Installation geometry and paper size

Fix the QR at the bottom of the ring, as flat and parallel to the ring plane as
possible, facing the drone. Its center is not the flight target. Circle-center
error controls position; QR plane normal controls yaw. If several circles are
visible, favor the one above and horizontally near the QR. The broad association
gate requires the QR center to lie below the circle center, within 1.25 radii
horizontally and 2.5 radii vertically. If no circle matches, translation stops.

The approximately 10 x 10 cm measurement is for the entire paper. It is not
necessarily the QR symbol's actual side length after excluding the white margin.
The current pose solver uses a unit square and only its orientation, so no paper
size is treated as a metric QR size, and no metric QR distance is published or
used for control. Forward/backward control still uses `target_radius` on the
360 x 270 circle-detection image. A future distance controller would require the
measured symbol side length or measured ring dimensions.

Keep the black/white QR crisp and its white quiet zone unobstructed. A clipped,
small, blurred, folded, or reflective QR may not decode reliably. Approximately
parallel installation creates an approximately correct ring normal; flattening
the mount is preferable to compensating an unknown error in software.

## Fixed angle parameters

All angles below are degrees. Defaults are 0 as requested:

- `camera_pitch_deg`: positive when the camera points downward relative to the body.
- `camera_yaw_deg`: positive when the camera points left relative to the body.
- `qr_plane_yaw_offset_deg`: known QR-plane normal yaw minus actual ring-plane
  normal yaw, positive toward the body's left. This is subtracted from estimated
  yaw. It compensates only a measured horizontal installation offset, not arbitrary
  bending, pitch, or roll errors in the QR surface.

Camera mounting uses optical axes (right/down/forward), conversion to body axes
(forward/left/up), then Rz(yaw) Ry(pitch). The blue cross is the compensated
body-forward aim point. If that point is outside the image, control stops.
These parameters are mounting corrections, not fixed angular velocity or a world
heading. Example only, for a measured 10-degree downward camera mounting:

```bash
roslaunch rmtt_tracker rmtt_circle_tracker.launch camera_pitch_deg:=10 camera_yaw_deg:=0 qr_plane_yaw_offset_deg:=0
```

## Detection, quality checks, and control

QR decoding runs on the original image resolution. Four ordered QR corners and
calibrated intrinsics are used in IPPE square PnP, followed by reprojection
refinement. The two pose candidates are checked for positive depth and fit;
conflicting normals with similarly good fits are rejected. This reduces, but does
not eliminate, planar-pose ambiguity and corner-noise sensitivity.

- `qr_content`: `nwpu`, exact content match. Duplicate matching QRs are rejected.
- `qr_min_side_px`: 40 pixels, minimum of the four observed edges at original resolution.
- `qr_max_reprojection_error`: 2.5 pixels RMS, after pose refinement.
- `yaw_filter_alpha`: 0.35, exponential smoothing of accepted yaw observations.
  Invalid QR results immediately invalidate the estimate; smoothing does not hold
  the last command after target loss.

Circle and QR estimates come from the same captured frame. Circle-center direction
is corrected using camera calibration, distortion, and mounting angles, then drives
lateral and vertical velocity. Radius error drives forward/backward velocity.
Yaw follows the QR plane normal rather than the circle center. If yaw error exceeds
`yaw_tolerance_deg` (10 degrees), forward/backward motion pauses. With a fresh QR
but no associated circle, only yaw alignment is allowed.

An invalid/missing QR, missing calibration, or image older than `image_timeout`
(default 0.5 seconds, including processing time) produces zero velocity. Normal
shutdown also publishes zero velocity. Default speed limits are 0.2 m/s on forward,
lateral and vertical axes and 0.5 rad/s yaw. `deadband` is a private parameter:
0.05 for dimensionless translation errors and 0.05 rad for yaw.

Detection-only preview:

```bash
roslaunch rmtt_tracker rmtt_circle_tracker.launch enable_control:=false
```

`show_image:=false` disables GUI windows. Q or Esc stops a displayed node.
`circle_msg` retains the previous custom ROI convention: x/y are center coordinates,
width is radius, height is zero. No circle produces all zeros. Do not also run
`rmtt_circle_detection.py` on the same topic.

The launch preserves your current Hough threshold. Tune `min_radius`, `max_radius`,
and `hough_threshold` to the actual ring; oblique views can prevent circle detection
until yaw alignment improves. The calibration must match the real drone camera.
The implementation has been validated offline, not in flight.

Offline tests:

```bash
python3 src/rmtt_ros/rmtt_tracker/test/test_circle_tracker.py
```

## Planned ring mission parameters

`config/ring_mission.yaml` records measured ring height, mat dimensions, landing
coordinates, and distances before/after the ring. Lengths are meters; yaw is
counterclockwise degrees from the map +x axis. Fill the required values and
confirm the coordinate convention before setting `parameters_confirmed: true`.
The 0.60 m before/after distances are editable initial planning values, not
flight-validated values. Ring x/y and plane normal remain vision-estimated.
This configuration is for the future mission state machine; the current circle
tracking node does not consume it or enforce its confirmation flag.
