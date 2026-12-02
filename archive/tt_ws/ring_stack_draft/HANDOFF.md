# Paused ring mission refactor

Paused at the user's explicit request on 2026-11-14. Resume only when the user
sends `continue`. Do not launch drone nodes or send flight commands while developing.

## User objective

Create three ROS Noetic packages: mission_control (master FSM and global YAML),
detection (ring + ordinary QR recognition), route_planner (waypoint/path generation).
Unify interfaces and explain phase 2 (stationary yaw scan, align plane yaw, estimate
and freeze ring map pose). User also provided cavayangtao/PythonRobotics and rmtt_ros
GitHub/Gitee URLs, with cloning conditional on need. Existing rmtt_ros is already in
workspace, so do not clone a second driver. PythonRobotics was inspected via GitHub;
no clone or third-party algorithm has been installed. Current staged planner uses
straight-line segments (splines could deviate through aperture), not PythonRobotics.
If retaining this choice, explain it accurately and do not claim library reuse.

## Actual hardware and configuration

Real Tello Talent drone, ROS Noetic, system /usr/bin/python3 (not Conda).
Ring inner diameter approximately 0.60 m. QR content exactly nwpu, ordinary QR,
approximately 10x10 cm entire paper, not measured symbol area. Mounted at bottom
of ring, approximately coplanar. Do not use QR paper size for metric depth.
Known ring height, map dimensions, and landing coordinates should be parameters;
user will fill values. Camera downward pitch/yaw corrections remain 0-degree
placeholders. Use camera_info. DJI flight map localization, frame/axis/scale must
be confirmed before armed flight. Official flight-map range was checked previously:
0.9-2.0 m height and 2.8x2.8 m effective programming area; different small pads
have independent coordinates/ranges. All path points require valid localization.

## Saved work

`create_stack.py` is a generator already executed in /tmp/ring_stack. Its ROOT is
still /tmp/ring_stack/packages, so do NOT run it without adapting the path.
`packages/` contains draft package files for all three new packages. They have NOT
been installed under src, built, or tested. CATKIN_IGNORE at this handoff root keeps
these unfinished packages out of workspace discovery. No real flight was started.

Generated drafts:
- detection: setup.py, CMake/package metadata, ring_detection/vision.py extracted
  from the previously tested rmtt_tracker circle code; node publishes camera-frame
  plane QuaternionStamped and metric ring-center PoseStamped, no actuator topics.
  Uses original-resolution QR decode, circle size and actual ring diameter for
  approximate front-facing depth. Camera pose quaternion z-axis encodes plane normal.
- route_planner: pure geometry + ROS node. Ring world pose x-axis encodes passage
  direction (yaw). Four waypoints: pre, center, post, landing hover. Also samples a
  nav_msgs/Path at configured spacing. Header stamp is preserved as plan identity.
- mission_control: pure geometry/config validation plus ROS FSM node. Explicit
  private start/stop/land Trigger services. Launching alone does not take off.
  States IDLE, TAKEOFF, SEARCH, WAIT_ROUTE, PRE_RING, CROSS_RING, GO_LAND, LAND,
  DONE, HOLD. Only this node publishes cmd_vel/takeoff/land. Uses pose history for
  nearest timestamp matching, checks pad id and pose freshness, multi-frame ring
  acquisition, then freezes route. Lost localization -> HOLD. Crossing ignores
  vision loss but checks cross-track/yaw. Landing does not fight onboard controller.
- global config staged at packages/mission_control/config/mission.yaml preserves
  the old config's existing measurements, adds topics, timing, calibration, flight
  bounds, gains and clearances. parameters_confirmed and localization convention
  confirmation are false. Unknown map boundaries/measurements remain zeros.

## Immediate next work / known draft issues

1. Review and fix drafts BEFORE installing them. They are untested, not finished.
2. mission start must reset self.hold, old acquisition metadata and old plan state;
   it currently resets only some fields. Prevent reusing a previous takeoff target.
3. Add takeoff settling interval / minimum airborne height before regular velocity
   control, so it does not conflict with onboard takeoff. Parameters needed.
4. Reject duplicate/out-of-order ring observation stamps so stable acquisition
   cannot count one repeated frame as multiple independent frames.
5. Extend parameter validation: all bounds finite and correct lengths, heights and
   landing point within bounds, positive timeouts/limits, samples/window, QR radius
   parameters, maximum search yaw rate, camera mounting bounds, ring clearance
   tolerance consistency. Avoid unbounded raw scan yaw rate bypassing speed limits.
6. Validate route geometry in main controller, not just 4 finite in-bounds poses:
   correct map frame/stamp identity, center between pre/post, same ring height,
   proper forward direction and distances, last target matching landing config.
7. Write README/interface contracts and phase-2 explanation. In ROS, package names
   are lowercase: mission_control, detection, route_planner. No GUI in new perception
   node; RViz can use published path/target. Old controller must not concurrently
   publish cmd_vel. with_driver launch option defaults false.
8. Add meaningful offline tests: generated nwpu QR and normal output; wrong content,
   malformed camera_info and stale images; metric-size projection near head-on;
   pose/mount transformations; route/corridor geometry; confirmation gate; mocked
   mission transitions, loss of localization, crossing deviation, single-shot
   takeoff/land, no commands before start, old plan rejection, stop behavior.
9. Register test installation/dependencies (mission tests may import detection and
   route modules; ensure catkin build order). Existing generated package metadata is
   minimal and should be reviewed. Mission depends on detection/route at runtime.
10. Add README.md BEFORE building; mission CMake already installs README.md but the
    file has not been created. Check Python source syntax and generated XML/YAML.
11. Install new packages under existing git repo src/rmtt_ros so new work is tracked,
    preserving all existing user edits. No existing source needs deleting/moving.
    The task staging source paths may require escalation outside writable roots.
12. Build with system Python, run tests and launch parsing offline. Never auto-call
    /mission_control/start or start real flight to verify development changes.
13. Explain physical limitations: Hough circle may choose outer edge rather than
    known 60cm inner edge; requires actual image validation. Initial range estimate
    is approximate for near-frontal views and uses an obliquity gate. QR plane
    mounting/camera extrinsic errors propagate into map. No obstacle avoidance in
    sparse straight-line planner. Existing /pose conventions are not verified.

## Existing repo state

Repository src/rmtt_ros has user edits and previously added tracker code. Do not
reset them. Old ring_mission.yaml still lives under rmtt_tracker/config and is not
used by current legacy tracker; new global configuration should be authoritative
for the new stack, documented accordingly. The old packages remain intact.

## Relevant primary sources already read

https://github.com/cavayangtao/PythonRobotics
https://docs.opencv.org/4.x/d5/d1f/calib3d_solvePnP.html
https://dl.djicdn.com/downloads/RoboMaster%20TT/RoboMaster_TT_Mission_Pad_and_Flight_Map_User_Guide_en.pdf
