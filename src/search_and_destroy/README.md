# TNT Search and Approach

This ROS 2 package adds an action server that searches for the Minecraft TNT
class with the OAK-D YOLO model, points the camera at the detection, and drives
toward it. The action is named `/search_tnt` and its type is
`search_and_destroy_interfaces/action/SearchTnt`.

## Workflow

1. `tnt_detector` runs the DepthAI YOLO archive on the OAK-D and publishes the
   most confident qualifying detection on `/tnt/detection` as
   `[center_x, confidence, box_width, box_height]`. Coordinates and dimensions
   are normalized to the image. An empty array means there is no current TNT
   detection. The default class index is `0`.
2. `servo_turn` controls the pan Arduino through `/camera/manual_servo_angle`
   and publishes camera yaw relative to the car on `/camera/relative_angle`.
   Its existing gear mapping turns the servo's 0–270 degree travel into a
   360-degree camera sweep.
3. The action first stops the car, moves the camera to the +180-degree end of
   its range, then sweeps through 360 degrees toward -180 degrees. It confirms
   a target over multiple detector updates. During the sweep it combines the
   camera yaw with the TNT's horizontal pixel offset and the configured camera
   field of view to calculate bearing relative to the car.
4. The action publishes throttle and steering requests on
   `/movement/request`. If the target is behind the car, it backs toward it;
   otherwise it drives forward while steering toward the bearing. If YOLO
   loses the target, the car stops and the camera resumes searching.
5. `movement` clamps throttle and steering, then publishes the UCSD actuator
   command `geometry_msgs/Twist` on `/cmd_vel`. The UCSD `vesc_twist_node`
   subscribes there and translates `linear.x` to VESC motor RPM and `angular.z`
   to the car steering servo command. The adapter publishes zero throttle when
   movement requests stop arriving.

```mermaid
flowchart LR
    OAK[OAK-D YOLO detector] -->|normalized TNT box| A[Search action]
    A -->|angle steps| S[Camera servo node]
    S -->|Arduino serial| MCU[Pan Arduino]
    S -->|camera yaw| A
    A -->|Twist request| M[Movement safety adapter]
    M -->|/cmd_vel| U[UCSD Adafruit or VESC actuator]
    U --> C[Car]
```

The detector currently provides 2-D boxes, not stereo range. The action uses
normalized bounding-box area as a stopping proxy: it stops when
`box_width * box_height >= stop_bbox_area`. Calibrate this threshold for the
target size and camera setup. The steering calculation also assumes a 70-degree
horizontal field of view and the sign convention used by the existing camera
and actuator code; tune `camera_fov_deg` if needed.

## Build and launch

From the ROS 2 workspace root, with the UCSD packages available:

```bash
python3 -m pip install 'depthai>=3' pyserial
colcon build --packages-up-to search_and_destroy
source install/setup.bash
ros2 launch search_and_destroy tnt_search.launch.py \
  model_path:=/absolute/path/to/tnt-model.tar.xz \
  serial_port:=/dev/serial/by-id/usb-Arduino_UNO_R4_Minima_38131A0F3632303314A633334B572F2B-if00 \
  target_class_id:=0 \
  minimum_confidence:=0.5 \
  camera_fov_deg:=70.0
```

The launch file starts the YOLO detector, camera pan Arduino node, movement
adapter, action server, and the UCSD `vesc_twist_node` driver by including
`ucsd_robocar_actuator2_pkg/launch/vesc_twist.launch.py`. Here, `Twist` is the
standard ROS command type; `vesc_twist_node` consumes it on `/cmd_vel` and
controls the VESC. Do not launch the VESC driver a second time or run another
car-control publisher such as lane following at the same time.

The detector opens the OAK-D directly through DepthAI, so do not launch another
driver that tries to own the same camera at the same time.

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
progress, bearing, and confidence. The result reports success or the reason
the action stopped. The action accepts cancellation and publishes a stop
command when it finishes.

Useful checks:

```bash
ros2 action list
ros2 topic echo /camera/relative_angle
ros2 topic echo /tnt/detection
ros2 topic echo /cmd_vel
```
