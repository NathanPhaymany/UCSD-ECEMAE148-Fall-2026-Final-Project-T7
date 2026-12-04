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
with serial read/write permissions. If it only exposes a fixed numbered port,
update its device mapping and recreate the container after a port change.

`sudo mknod -m 660 /dev/ttyACM1 c 166 1` only creates the node for ACM minor 1;
it does not identify the Arduino or prevent port swaps. Use it only if the
host confirms the Arduino currently resolves to `/dev/ttyACM1` and that node
is missing in the container. It does not create the by-id link or grant
container device access, and the resulting ownership must allow the ROS user
to read and write the device. Normally the host creates device nodes itself.

The UCSD VESC client still defaults to `/dev/ttyACM0`. For both devices to be
independent of plug-in order, configure that client with the VESC's own
`/dev/serial/by-id/` path from `ls -l /dev/serial/by-id/` on the host. Do not
use the Arduino ID for the VESC.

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
