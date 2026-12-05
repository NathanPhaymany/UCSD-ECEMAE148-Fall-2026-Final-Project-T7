# TNT Search and Approach

This ROS 2 package provides the `/search_tnt` action, which searches for a TNT
detection, estimates its bearing relative to the car, and approaches it. The
detector can run on the Pi outside Docker and send detections over UDP, or run
inside Docker and publish directly to ROS. Select the controller input with
`detection_source:=udp` (default) or `detection_source:=direct`.

## Workflow (default UDP mode)

1. The Pi-side YOLO program detects TNT and sends version 1 JSON datagrams to
   UDP port `5005` on the host. Each detection contains a normalized bounding
   box, center, confidence, and label. No-detection packets clear the previous
   target.
2. `udp_detection_receiver` runs with the ROS stack and publishes the JSON as a
   `std_msgs/String` on `/tnt_detection`. The action server parses that packet
   and uses the target's normalized `center_x`, confidence, and box bounds.
3. `servo_turn` controls the camera pan Arduino through
   `/camera/manual_servo_angle` and publishes camera yaw relative to the car on
   `/camera/relative_angle`. Its gear mapping turns the servo's 0–270 degree
   travel into a 360-degree camera sweep.
4. The action stops the car, moves the camera to the +180-degree end of its
   range, then sweeps 360 degrees toward -180 degrees. It confirms a target
   over multiple detection updates and combines camera yaw with the TNT's
   horizontal image offset and camera field of view to estimate the bearing.
5. The action publishes throttle and steering requests on `/movement/request`.
   If the target is behind the car, it backs toward it; otherwise it drives
   forward while steering toward the bearing. If detection is lost, it stops
   and resumes searching.
6. `movement` clamps throttle and steering and publishes
   `geometry_msgs/Twist` on `/cmd_vel`. The included UCSD `vesc_twist_node`
   translates `linear.x` to VESC motor RPM and `angular.z` to the car steering
   servo command. The adapter stops the car when movement requests go quiet.

```mermaid
flowchart LR
    P[Pi YOLO process outside Docker] -->|UDP JSON :5005| R[UDP receiver in ROS container]
    R -->|/tnt_detection String| A[Search action]
    A -->|camera angle steps| S[Camera servo node]
    S -->|Arduino serial| MCU[Pan Arduino]
    S -->|camera yaw| A
    A -->|Twist request| M[Movement adapter]
    M -->|/cmd_vel| V[UCSD VESC driver]
    V --> C[Car]
```

The detector sends 2-D boxes, not stereo range. The action uses normalized
box area as a stopping proxy: it stops when
`box_width * box_height >= stop_bbox_area`. Calibrate this threshold for the
target size and camera setup. The default horizontal field of view is 70
degrees; tune `camera_fov_deg` if needed.

## Build and launch

Build the ROS workspace and source its overlay:

```bash
colcon build --packages-up-to search_and_destroy
source install/setup.bash
```

Start the Pi-side YOLO program directly on the Pi, outside Docker. It must send
the version 1 UDP JSON packets to `127.0.0.1:5005`. Because the receiver binds
to loopback, the ROS 2 container must use host networking so that both
processes share that address. Then run the core launch inside the ROS
environment:

```bash
ros2 launch search_and_destroy tnt_search.launch.py \
  serial_port:=/dev/serial/by-id/usb-Arduino_UNO_R4_Minima_38131A0F3632303314A633334B572F2B-if00 \
  udp_port:=5005 \
  camera_fov_deg:=70.0 \
  minimum_confidence:=0.5
```

This launch starts the UDP receiver, camera pan Arduino node, movement adapter,
action server, and UCSD VESC driver. Do not launch the VESC driver a second
time or run another car-control publisher such as lane following at the same
time.

## Compare UDP and direct detection

The controller accepts either input via `detection_source:=udp|direct` (default:
`udp`). Only the selected input is subscribed to. Both modes use the same
confidence threshold, target-loss timeout, search logic, and movement controls.
Restart the launch to change modes; do not run both full launches together.

For UDP, run the Pi-side detector as described above, then inside Docker:

```bash
source_ros2
cd /home/projects/ros2_ws
source install/setup.bash
ros2 launch search_and_destroy tnt_search.launch.py \
  detection_source:=udp minimum_confidence:=0.5
```

For direct detection, stop the Pi-side detector and the previous full launch
first. Start the detector in its own Docker terminal using the tested Python
environment (DepthAI 3.12.2). This environment must already be installed:

```bash
source_ros2
source /home/projects/ros2_ws/install/setup.bash
cd /home/projects/ros2_ws/model
tar -cJf tnt-direct-test.tar.xz config.json weights.superblob buildinfo.json &&
/home/projects/tnt_depthai_env/bin/python \
  -m search_and_destroy.tnt_detection --ros-args \
  -p model_path:=tnt-direct-test.tar.xz \
  -p target_class_id:=0 -p minimum_confidence:=0.5
```

In a second Docker terminal, start the controller:

```bash
source_ros2
cd /home/projects/ros2_ws
source install/setup.bash
ros2 launch search_and_destroy tnt_search.launch.py \
  detection_source:=direct minimum_confidence:=0.5
```

Direct mode does not start the UDP receiver or a second detector. It subscribes
to `/tnt/detection` (`Float32MultiArray`: center, confidence, width, height).
UDP mode subscribes to `/tnt_detection` (`String` JSON). Empty detections clear
the target in either mode; a stopped input expires using the existing timeout.
The full launch still starts the Arduino and VESC drivers using their
persistent by-id paths. Do not override these with numbered USB ports.
The container must expose the host's device links and their target nodes.

After updating the source, rebuild with
`colcon build --packages-up-to search_and_destroy` and source `install/setup.bash`
in each terminal. Activating the detector environment alone may not change the
Python interpreter used by `ros2 run`; use the explicit Python command above.

Compare runs using the same model, confidence, camera settings, scene, and
action goal. Use `ros2 topic hz /tnt/detection` for direct mode and
`ros2 topic hz /tnt_detection` for UDP. Publication rate is not end-to-end
latency: the UDP send timestamp excludes capture/inference time, and the direct
array has no timestamp. These tests compare the complete pipelines, including
their different queue and polling settings, rather than isolating UDP cost.

## V2 camera-only scan with early pause

`tnt_scan_stage_v2` is a separate experiment based on the `debug-tools`
camera tracking stage. It does not change `/search_tnt` or command the car.
Select `detection_source:=udp` (default, receiver JSON) or
`detection_source:=direct` (in-container detector array). Only the selected
input is subscribed to. Confirmation and tracking settings are identical.

The camera pauses its sweep on the first fresh detection with confidence at
least `pause_confidence` (default 0.7). It waits for the outstanding camera
command's angle feedback and movement interval, then a `settle_sec` delay
(0.3 seconds). Three distinct valid updates received after that delay, each
at least `minimum_confidence` (0.5), confirm the target. The triggering frame
does not count toward those three. Missing, stale, or low-confidence
observations reset the count.

Confirmation has a total deadline of `confirmation_timeout_sec` (1.5 seconds
from the initial candidate). Failure resumes scanning, with a `retry_delay_sec`
of 0.5 seconds before another candidate can pause it. Success switches to
centering and continuous tracking, using a 3-degree centered tolerance.
Target loss resumes scanning after the tracking stage's 1-second loss timeout.

Tracking now uses small, separated corrections to reduce the large oscillations
observed with both UDP and direct input. Defaults are `align_gain:=0.25` and
`max_align_step_deg:=2.0`. After each correction, the stage waits for camera
feedback and the movement interval, then `tracking_settle_sec:=0.6`, and requires
a detection received after that settling window. It does not reuse detections
received during the move/wait for the next correction. Once within
`align_tolerance_deg:=3.0`, it holds until the error exceeds
`align_resume_tolerance_deg:=5.0`. All five settings are launch arguments; the
resume tolerance must be at least the centered tolerance.

The tracking delay is separate from `settle_sec`, which applies only to initial
acquisition. `settling_after_correction` and `waiting_for_post_settle_detection`
are expected tracking statuses. Debug output includes the received observation's
age, maximum correction, and tracking settling delay. Age is since reception,
not capture. These changes passed software tests including a simulated delayed
detector, but still need physical validation; unknown capture/inference latency,
camera calibration, and target switching can still cause tracking error.

Build and run in the sourced ROS container, with the Pi UDP detector running:

```bash
colcon build --packages-up-to search_and_destroy
source install/setup.bash
ros2 launch search_and_destroy tnt_scan_stage_v2.launch.py \
  pause_confidence:=0.7 settle_sec:=0.3 confirmation_timeout_sec:=1.5
```

In UDP mode this launch starts only the receiver, camera servo, and v2 stage. Stop other
camera-command publishers and duplicate receivers/servo nodes first. If those
dependencies are already running, run only the stage instead:

```bash
ros2 run search_and_destroy tnt_scan_stage_v2
```

### V2 using the in-Docker detector

Stop the Pi-host detector, standalone UDP receiver, and any previous camera
scan launch first. Rebuild and source the overlay after pulling the update.
Use the existing container with camera USB access and the existing
`/home/projects/tnt_depthai_env` environment described above.

In Docker terminal 1, start the detector (no car or camera-pan commands):

```bash
cd /home/projects/ros2_ws
source_ros2
source install/setup.bash
export ROS_DOMAIN_ID=7
cd model
tar -cJf tnt-direct-test.tar.xz config.json weights.superblob buildinfo.json &&
/home/projects/tnt_depthai_env/bin/python \
  -m search_and_destroy.tnt_detection --ros-args \
  -p model_path:=tnt-direct-test.tar.xz \
  -p target_class_id:=0 -p minimum_confidence:=0.5
```

In Docker terminal 2, start v2 with the same settings as the UDP test:

```bash
cd /home/projects/ros2_ws
source_ros2
source install/setup.bash
export ROS_DOMAIN_ID=7
ros2 launch search_and_destroy tnt_scan_stage_v2.launch.py \
  detection_source:=direct scan_rate_deg_s:=15.0 \
  pause_confidence:=0.7 minimum_confidence:=0.5 \
  settle_sec:=0.3 acquire_frames:=3 confirmation_timeout_sec:=1.5 \
  align_gain:=0.25 max_align_step_deg:=2.0 tracking_settle_sec:=0.6 \
  align_tolerance_deg:=3.0 align_resume_tolerance_deg:=5.0
```

Direct mode launches only the servo and v2 stage. It does not start the UDP
receiver, detector, VESC, movement adapter, or driving action. If the servo is
already running, use only `ros2 run search_and_destroy tnt_scan_stage_v2
--ros-args -p detection_source:=direct` instead of another launch.

In another sourced Docker terminal with `ROS_DOMAIN_ID=7`, use
`ros2 topic echo /tnt/detection` to inspect `[center_x, confidence, width, height]`
or an empty array when no target qualifies. Use `ros2 topic hz /tnt/detection`
to compare publication rates, and `/tnt_debug/scan_v2` to observe tracking.
This compares whole detection pipelines, not just UDP overhead; capture-time
angle synchronization is not provided by selecting direct input. The conservative
tracking settings above apply to both sources.

### Observe either v2 input mode

Observe it from a separate sourced terminal:

```bash
ros2 topic echo /tnt_debug/scan_v2
```

Check `confirming` followed by `aligning`/`aligned` with a visible TNT; briefly
show and remove the target to check `candidate_not_confirmed_resuming_scan`.
Once aligned, move TNT sideways to check tracking, then remove it to check
`target_lost_resuming_scan`. `confirmation_count` reports progress. The
`camera_command_deg` field is the last command, not a command issued every
debug update. Observe `/camera/manual_servo_angle` to check actual publishing.

The pause stops new increments; it cannot cancel a move already sent. Servo
feedback acknowledges commands, not measured physical arrival. Detections
still lack capture-time camera angles: settling reduces motion overlap but
does not guarantee delayed images have drained. Tune the settling delay and
confirmation deadline against measured detector timing. This is not yet a
validated fix for the driving behavior or a highest-confidence full-sweep search.

The pure confirmation-policy tests can run without ROS from the repository root:

```bash
PYTHONPATH=src/search_and_destroy python -m unittest discover \
  -s src/search_and_destroy/test -p test_scan_confirmation.py
```

## Arduino serial connection

The Arduino node and launch file default to the persistent USB ID above, so
the Arduino can move between `/dev/ttyACM0` and `/dev/ttyACM1` without changing
its configuration. Override `serial_port` when using a different Arduino.

Check the link on the Linux host and inside the container running ROS:

```bash
ARDUINO=/dev/serial/by-id/usb-Arduino_UNO_R4_Minima_38131A0F3632303314A633334B572F2B-if00
ls -l "$ARDUINO"
readlink -f "$ARDUINO"
test -c "$ARDUINO" && echo 'Arduino device is available'
```

The container needs access to both the by-id symlink and its target device,
with serial read/write permissions. The current privileged `robocar_team7`
container uses `--mount type=bind,src=/dev,dst=/dev` so it sees host-managed
device links and nodes. Preserve this mount when recreating it; the repository's
original Docker launcher has not yet been updated to add it. Preserve the
workspace and installed dependencies, including the installed PyVESC patch,
before replacing a container. No manual `mknod` or fixed numbered-port symlink
is required with this setup. Restart affected ROS nodes after a disconnect.

The UCSD VESC client and odometry configuration default to
`/dev/serial/by-id/usb-STMicroelectronics_ChibiOS_RT_Virtual_COM_Port_304-if00`.
Leave both drivers on their persistent defaults so connection order does not
select the wrong device.

## Start an action

In another sourced ROS 2 terminal:

```bash
ros2 action send_goal /search_tnt \
  search_and_destroy_interfaces/action/SearchTnt \
  "{scan_rate_deg_s: 30.0, approach_speed: 0.05, stop_bbox_area: 0.12, timeout_sec: 60.0}" \
  --feedback
```

The goal sets scan rate in degrees per second, maximum absolute throttle,
normalized box-area stop threshold, and total timeout. Feedback reports the
current phase (`positioning_camera`, `scanning`, or `approaching`), scan
progress, bearing, and confidence. The action accepts cancellation and sends a
stop command when it finishes.

Useful checks:

```bash
ros2 action list
ros2 topic echo /camera/relative_angle
ros2 topic echo /tnt_detection
ros2 topic echo /cmd_vel
```
