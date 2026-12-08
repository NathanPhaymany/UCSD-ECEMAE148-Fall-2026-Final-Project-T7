# TNT Search and Approach

This ROS 2 package provides the `/search_tnt` action, which searches for a TNT
detection, estimates its bearing relative to the car, and approaches it. The
detector can run on the Pi outside Docker and send detections over UDP, or run
inside Docker and publish directly to ROS. Select the controller input with
`detection_source:=udp` (default) or `detection_source:=direct`.

## Live bounding-box area monitor

With the detector already running, use this separate node to tune
`stop_bbox_area`. It subscribes to detections and never commands the vehicle or
camera. Inside the sourced Docker workspace:

```bash
cd /home/projects/ros2_ws
source_ros2
colcon build --packages-select search_and_destroy
source install/setup.bash
export ROS_DOMAIN_ID=7
ros2 run search_and_destroy bbox_area_monitor
```

Direct detections are the default. For UDP receiver output, run
`ros2 run search_and_destroy bbox_area_monitor --ros-args -p detection_source:=udp`.
The existing detector/UDP receiver must already be running; this node opens no
camera or UDP socket. Override `detection_topic` if using a remapped input.

The node publishes `std_msgs/msg/Float32` on `/tnt/bbox_area` for each detection
and prints normalized width, height, area, and percentage once a second.
For example, width `0.4` and height `0.3` gives area `0.12` (12% of the image),
which is directly comparable to the action's `stop_bbox_area`. Missing/invalid
detections publish zero; a silent stream is cleared after
`observation_timeout_sec` (default 0.5 seconds). In another sourced terminal:

```bash
ros2 topic echo /tnt/bbox_area
```

## FINAL_APPROACH for a high-mounted camera

`stop_bbox_area` keeps its name and action field type for existing clients, but
its behavior changes: normalized bounding-box **width * height** now triggers
FINAL_APPROACH rather than immediately reporting success. There are no added
action fields. Existing launch commands work with the defaults below.

This extends `codex/tnt-final-creep` (commit `5b7e095`), retaining its five-field
direct detections (`center_x, confidence, width, height, bottom_y`), support for
legacy four-field messages, UDP bottom-edge data, and debug fields. The original
creep default was 0.09 throttle for 0.6 seconds, with steering retained. This
version uses 0.02 by default, caps it by the goal throttle, and holds zero
steering after entry. It sends a constant throttle request; it does not ramp
acceleration or command full throttle.

The existing `final_trigger_bottom_y` (0.90) now slows visual approach when the
box nears the bottom of the image. Bottom position alone no longer starts
blind motion: reliable area and vehicle alignment are required. The existing
`final_approach_timeout_sec` (0.6) and `final_trigger_frames` (3) remain usable.
The newer `final_approach_duration_sec` and `final_approach_confirm_frames`
override those settings when explicitly supplied.

Entry requires the existing settled, acknowledged camera lock, fresh detections,
and three distinct qualifying updates at/above `stop_bbox_area`. Each must have
confidence at least `max(minimum_confidence, pause_confidence)` and a car-relative
bearing within 5 degrees of the forward or reverse axis. Centering the image
alone is insufficient because camera yaw also contributes to vehicle bearing.
Missing/stale detections or an unqualified control update reset the count;
reusing one detection on several control ticks does not increase it. At close
range the visual approach slows while turning, then holds translation while
confirming the entry conditions.

Once entered, FINAL_APPROACH is latched for that goal. The server stops running
the scan/alignment controller and holds zero steering, retaining the forward or
reverse direction selected at entry. Losing the box, including complete loss of
the detection stream, cannot restart scanning or abort this short motion. The
server continues publishing commands so the movement watchdog remains effective
if the server itself stops sending. The requested throttle is the smaller of
`final_approach_speed` and the goal's `approach_speed`; these are normalized
VESC throttle commands, not calibrated metres per second.

| Launch argument / server parameter | Default | Meaning |
| --- | --- | --- |
| `final_approach_speed` | `0.02` | Positive throttle magnitude, maximum `0.1` |
| `final_approach_timeout_sec` | `0.6` | Maximum latched motion time, in `(0, 5]` seconds |
| `final_approach_duration_sec` | follows timeout | Optional duration override, in `(0, 5]` seconds |
| `final_approach_alignment_deg` | `5.0` | Vehicle axis tolerance, in `(0, 15]` degrees |
| `final_approach_confirm_frames` | `3` | Distinct qualifying control observations, minimum `2` |
| `contact_topic` | empty | Optional `std_msgs/msg/Bool` sensor topic; `true` means contact |
| `emergency_stop_topic` | `/emergency_stop` | `std_msgs/msg/Bool`; `true` stops motion and aborts the goal |

A contact assertion during FINAL_APPROACH stops immediately in the callback;
even a short pulse is retained until completion. An already asserted contact
also stops entry immediately. Without contact, the final duration bounds motion.
Both endings return success for completion of the requested approach, but the
result message explicitly distinguishes confirmed contact from elapsed duration.
Elapsed duration does **not** prove contact. Cancellation, shutdown, exceptions,
and the overall goal deadline still stop/abort the approach; the overall timeout
can end it sooner than the final duration. An emergency-stop pulse aborts the
active goal even if released before the next control tick. New goals are rejected
while emergency stop is asserted. The movement adapter independently inhibits
requests while that same topic is asserted. This software topic supplements
the vehicle's physical emergency stop.

Feedback uses `phase: final_approach`; `/tnt_debug/scan_v2` reports
`state: FINAL_APPROACH`. Entry logs the triggering area, vehicle bearing, throttle,
and duration; the result log gives the stopping reason. A new accepted goal
clears the final latch, confirmation count, timer, and per-goal stop history and
requires new detection confirmation. Sensor assertions themselves are preserved.

### Raspberry Pi Docker build and software tests

These changes are on `codex/final-approach-from-creep`, based on
`origin/codex/tnt-final-creep` (which extends `action`). Fetch the feature branch
before building. Preserve any local source edits before switching branches;
do not discard or automatically reapply them over this implementation.
From the Pi host, enter the existing container:

```bash
docker start robocar_team7
docker exec -it robocar_team7 bash
```

Inside Docker, first obtain the feature branch (with a clean tracked working tree):

```bash
cd /home/projects/ros2_ws
git status --short
git fetch origin
git switch --track origin/codex/final-approach-from-creep
```

If the local feature branch already exists, use
`git switch codex/final-approach-from-creep` instead. Then build and test:

```bash
cd /home/projects/ros2_ws
source_ros2
export ROS_DOMAIN_ID=7
colcon build --packages-up-to search_and_destroy
source install/setup.bash
colcon test --packages-select search_and_destroy_interfaces search_and_destroy \
  --event-handlers console_direct+
colcon test-result --verbose
```

The deterministic tests run the real server/tracker and movement logic with fake
ROS transport and a simulated clock. They do not command hardware. Run them
directly (also works without ROS):

```bash
PYTHONPATH=src/search_and_destroy:src/search_and_destroy/test \
  python3 -m unittest test_camera_alignment test_detection_utils \
  test_scan_confirmation test_tracked_action
```

Start the detector using the existing direct/UDP instructions, then run the full
stack with the new tuning arguments, for example:

```bash
ros2 launch search_and_destroy tnt_search.launch.py \
  detection_source:=direct align_resume_tolerance_deg:=4.0 \
  final_approach_speed:=0.02 final_approach_timeout_sec:=0.6 \
  final_approach_alignment_deg:=5.0 final_approach_confirm_frames:=3
```

If a contact sensor publisher exists, add `contact_topic:=/bumper/contact` (or
its actual topic). Keep the existing action goal format, for example:

```bash
ros2 action send_goal /search_tnt \
  search_and_destroy_interfaces/action/SearchTnt \
  "{scan_rate_deg_s: 15.0, approach_speed: 0.02, stop_bbox_area: 0.12, timeout_sec: 90.0}" \
  --feedback
```

Tune the area trigger to engage **before** the target falls below the image.
Validate throttle and duration at low speed on the actual vehicle; no distance
or successful physical contact can be inferred from this software test suite.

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
4. On a goal, the action uses the tested v2 camera controller: stop the car,
   position toward +180 degrees, sweep, pause on a strong candidate, confirm
   three fresh detections after settling, then center TNT using small corrections.
   Later sweeps reverse at the camera endpoints. It combines camera yaw with
   image offset and field of view to estimate the car-relative bearing.
5. The action publishes throttle and steering requests on `/movement/request`.
   If the target is behind the car, it backs toward it; otherwise it drives
   forward while steering toward the bearing. Driving starts only after camera
   alignment. The car pauses during camera corrections and their settling waits,
   or whenever detections are missing/stale, and resumes after fresh alignment.
   Sustained target loss resumes searching with the car stopped, unless the
   bounded FINAL_APPROACH state has already been latched (see below).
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

## Main action with tested v2 tracking

`tnt_search.launch.py` now embeds the same camera controller used by the v2
test inside the action server. Do not run `tnt_scan_stage_v2` alongside it:
the action owns camera commands while a goal is active. Without a goal, it
does not scan or drive. The servo still centers itself when its node starts.

The action uses the tested defaults: pause confidence 0.7, three confirmation
updates, initial settling 0.3 seconds, correction gain 0.25, maximum correction
2 degrees, tracking settling 0.6 seconds, centered tolerance 3 degrees, and
restart tolerance 5 degrees. These settings are exposed as launch arguments
with the same names used by the standalone test. Continuous tracking is
required by the driving action. The goal supplies the scan rate and throttle.

The car remains stopped through positioning, scanning, confirmation, and
initial centering. While approaching it stops before every camera correction,
waits for the acknowledged movement interval and tracking settling delay, and
requires a newly received centered observation before driving again. Before
FINAL_APPROACH, empty or
stale detections stop movement on the next control cycle (default 0.05 seconds;
stopped streams become stale after 0.5 seconds). A one-second target loss
resumes search. Cancellation, timeout, shutdown, and exceptions send a stop.
Each new goal requires new confirmation; the camera is not swept after a goal
finishes. The movement adapter's existing watchdog remains active.

The forward/reverse steering calculation is unchanged, including its switch
at a bearing of +/-90 degrees. Box area is a final-approach trigger, not measured
distance. The camera-only lock was observed on hardware; the integrated driving
sequence has software coverage and still needs a low-speed hardware test.

### Run the integrated action with direct detections

This setup runs the OAK-D detector inside `robocar_team7`, then runs the
integrated v2 search-and-approach action. The action stops the car for camera
corrections and resumes when the target is centered. It uses a 4-degree tracking
resume threshold so the camera corrects sooner after TNT drifts off-center.

Stop any standalone camera scan, servo node, or other process using the OAK-D
or VESC first. Open three Pi-host terminals. In the first, start the container
and enter it:

```bash
docker start robocar_team7
docker exec -it robocar_team7 bash
```

In the other two Pi-host terminals, enter the already-running container:

```bash
docker exec -it robocar_team7 bash
```

In a Docker terminal, check out and build the `action` branch:

```bash
cd /home/projects/ros2_ws
git status --short
git fetch origin
git switch action
git pull --ff-only origin action
source_ros2
export ROS_DOMAIN_ID=7
colcon build --packages-up-to search_and_destroy
source install/setup.bash
```

In **Docker terminal 1**, start the in-container detector:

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
  -p target_class_id:=0 \
  -p minimum_confidence:=0.5
```

In **Docker terminal 2**, launch the full action stack with the 4-degree
resume tolerance:

```bash
cd /home/projects/ros2_ws
source_ros2
source install/setup.bash
export ROS_DOMAIN_ID=7
ros2 launch search_and_destroy tnt_search.launch.py \
  detection_source:=direct align_resume_tolerance_deg:=4.0
```

This full launch starts the camera servo, movement adapter, action server,
and VESC driver. It uses the persistent Arduino and VESC paths described below.
Saved Pi-side VESC customizations are not automatically restored from a stash;
resolve any driver connection error before sending a goal.

In **Docker terminal 3**, send the search goal:

```bash
cd /home/projects/ros2_ws
source_ros2
source install/setup.bash
export ROS_DOMAIN_ID=7
ros2 action send_goal /search_tnt \
  search_and_destroy_interfaces/action/SearchTnt \
  "{scan_rate_deg_s: 15.0, approach_speed: 0.09, stop_bbox_area: 0.12, timeout_sec: 90.0}" \
  --feedback
```

Unlike the camera-only test, this goal can drive the car forward or backward.
Feedback includes `confirming`, `aligning`, `waiting_for_detection`, and
`approaching`, plus the search phases. `/tnt_debug/scan_v2` still shows the
camera tracker details and reports `publishes_car_commands: true` for the
integrated server. Do not confuse image centering with pointing the car toward
TNT: the car-relative bearing also includes camera yaw.
The action branch accepts `approach_speed` up to 0.1; use at most 0.09 with
this version. A locally modified action server may have a different limit.

## V2 camera-only scan with early pause

`tnt_scan_stage_v2` is a separate experiment based on the `debug-tools`
camera tracking stage. The standalone executable never commands the car;
the main action now reuses its controller as described above.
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
normalized box-area final-approach trigger, and total timeout. Feedback reports the
current phase (`waiting_for_camera`, `positioning_camera`, `scanning`,
`confirming`, `aligning`, `waiting_for_detection`, `approaching`, or
`final_approach`), scan
progress, bearing, and confidence. The action accepts cancellation and sends a
stop command when it finishes.

Useful checks:

```bash
ros2 action list
ros2 topic echo /camera/relative_angle
ros2 topic echo /tnt_detection
ros2 topic echo /cmd_vel
```
