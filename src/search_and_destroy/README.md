# TNT Search and Approach

This ROS 2 package provides the `/search_tnt` action, which searches for a TNT
detection, estimates its bearing relative to the car, and approaches it. The
camera and YOLO inference run directly on the Pi outside Docker. The ROS stack
receives detections over UDP, so the Docker container does not open the camera.

## Workflow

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
colcon build --packages-up-to search_and_destroy ucsd_robocar_actuator2_pkg
source install/setup.bash
```

Start the Pi-side YOLO program directly on the Pi, outside Docker. It must send
the version 1 UDP JSON packets to `127.0.0.1:5005`. Because the receiver binds
to loopback, the ROS 2 container must use host networking so that both
processes share that address. Then run the core launch inside the ROS
environment:

```bash
ros2 launch search_and_destroy tnt_search.launch.py \
  camera_serial_port:=/dev/ttyACM1 \
  udp_port:=5005 \
  camera_fov_deg:=70.0 \
  minimum_confidence:=0.5
```

This launch starts the UDP receiver, camera pan Arduino node, movement adapter,
action server, and UCSD VESC driver. Do not launch the VESC driver a second
time or run another car-control publisher such as lane following at the same
time.

## Test each stage separately

Build the two packages after changing these test tools:

```bash
colcon build --packages-up-to search_and_destroy ucsd_robocar_actuator2_pkg
source install/setup.bash
```

Do not run the full launch and a standalone copy of the same node at once.

### VESC connection

From the sourced ROS container, test only the VESC driver. It should log
`VESC connected` and remain running until Ctrl+C:

```bash
ros2 run ucsd_robocar_actuator2_pkg vesc_twist_node
```

The UCSD VESC client currently opens `/dev/ttyACM0` directly. The device must
be available inside the container. The node sends a zero-RPM command at
startup.

### Camera pan hardware check

In one sourced ROS terminal, start the camera Arduino node:

```bash
ros2 run search_and_destroy servo_turn \
  --ros-args -p serial_port:=/dev/ttyACM1
``` 

In another sourced ROS terminal, inspect its reported yaw:

```bash
ros2 topic echo /camera/relative_angle
```

In another terminal, run one endpoint reposition and full camera sweep. This
hardware check only commands the camera; it does not read detections or publish
car movement:

```bash
ros2 run search_and_destroy camera_scan_test
```

### Independent scan and camera lock

The scan stage can run without the `/search_tnt` action, movement adapter, or
VESC driver. It needs the camera servo node and UDP detection receiver, which
the dedicated launch starts for you. Start the Pi-side YOLO process first,
then run this in the ROS container:

```bash
ros2 launch search_and_destroy tnt_scan_stage.launch.py \
  camera_serial_port:=/dev/ttyACM1 \
  udp_port:=5005 \
  camera_fov_deg:=70.0 \
  minimum_confidence:=0.5
```

The stage moves the camera to its scan endpoint, sweeps until it receives
three consecutive TNT detections, and then centers the TNT in the image. It
publishes only camera commands and `/tnt_debug/scan`; it never publishes
`/cmd_vel` or `/movement/request`. By default it keeps the TNT centered while
new detections arrive, so it can compensate for image drift as a separate
driving controller moves or turns the car. It holds the camera when the target
is centered within `align_tolerance_deg` (default 2 degrees), and resumes
scanning if the target is lost. To adjust scanning or disable tracking after
the first alignment, pass launch arguments such as `scan_rate_deg_s:=15.0`,
`align_tolerance_deg:=3.0`, or `track_while_locked:=false`.

Watch the stage state in another terminal:

```bash
ros2 topic echo /tnt_debug/scan
```

Look for `state: "aligning"` and `status: "aligned"`. While the car turns,
tracking may issue small camera corrections; once the TNT is centered again,
the camera commands stop. Run the car's VESC/manual-motion controller
separately if you want it moving during this scan test. If the main
`tnt_search.launch.py` is already running, do not launch a second camera servo
or UDP receiver: leave that launch idle with no action goal and start only the
scan executable with `ros2 run search_and_destroy tnt_scan_stage`.

With the core launch active, you can add a slow straight drive request from a
separate terminal while the scan node runs:

```bash
ros2 topic pub -r 10 /movement/request geometry_msgs/msg/Twist \
  "{linear: {x: 0.02}, angular: {z: 0.0}}"
```

Stop the publisher with Ctrl+C; the movement adapter's watchdog then sends a
zero command. This request is for the core launch, which starts both the
movement adapter and VESC driver.

To check the lock behavior without live YOLO, run the UDP test sender from the
Pi host while the receiver and scan stage are active:

```bash
python3 src/search_and_destroy/search_and_destroy/udp_test_sender.py \
  --duration-sec 5 --center-x 0.65
```

The synthetic TNT appears right of image center, so the camera should issue
centering corrections and then report `aligned`. Do not run this sender while
an end-to-end action goal is active.

### UDP receiver

Start the receiver by itself in the ROS container:

```bash
ros2 run search_and_destroy udp_detection_receiver \
  --ros-args -p udp_port:=5005
```

From the Pi host, send synthetic packets without using the camera or YOLO
program:

```bash
python3 src/search_and_destroy/search_and_destroy/udp_test_sender.py \
  --duration-sec 5 --center-x 0.65
```

In the ROS container, `ros2 topic echo /tnt_detection` should show the
receiver JSON with a valid TNT target. Add `--no-detection` to verify that a
no-target packet clears the observation. Do not send synthetic detections
while an action goal is active; they can be interpreted as a real target.

### Approach controller

Run the preview tool after starting the receiver and camera servo. With its
default `actuate:=false`, it prints the computed bearing and Twist fields on
`/tnt_debug/approach` without commanding the car:

```bash
ros2 run search_and_destroy approach_debug
```

In another sourced ROS terminal, inspect the preview:

```bash
ros2 topic echo /tnt_debug/approach
```

To test low-speed movement through the movement adapter and VESC, explicitly
start the full launch with no action goal, then enable actuation with a speed
no higher than 0.03. Keep the car in a clear test area, and do not run a
`/search_tnt` goal at the same time:

```bash
ros2 run search_and_destroy approach_debug \
  --ros-args -p actuate:=true -p approach_speed:=0.02
```

### End-to-end action

After the individual nodes work, start the full launch and send one action goal.
The full launch already includes the receiver, camera servo, movement adapter,
action server, and VESC driver.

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
