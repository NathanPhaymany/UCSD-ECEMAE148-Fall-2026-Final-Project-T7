# Optional host detection sender

`oakd_yolo_ondevice.py` is copied from the working Pi script. Its model loading,
camera pipeline, confidence filtering, and terminal reporting are retained.
UDP is disabled unless `--udp-host` is provided. This is a sender only; it does
not publish ROS2 topics or command the servo or drivetrain.

## Run on the Pi, outside Docker

The UDP-enabled file is `tools/oakd_yolo_ondevice.py`. The separate
`model/oakd_yolo_ondevice.py` preview script does not accept UDP flags.
An older copy in `~/oak_host_test` may also lack them.

For the existing `robocar_team7` container, first pull `action` inside Docker:

```bash
cd /home/projects/ros2_ws && git pull --ff-only origin action
```

Then use a Pi **host** terminal to copy the sender under a distinct name,
leaving the original host script intact:

```bash
docker cp robocar_team7:/home/projects/ros2_ws/tools/oakd_yolo_ondevice.py \
  ~/oak_host_test/oakd_yolo_udp.py
source ~/oak_host_env/bin/activate
python ~/oak_host_test/oakd_yolo_udp.py --help
```

Verify help lists `--udp-host` and `--udp-port`. Stop other camera detector
processes, then run:

```bash
python -u ~/oak_host_test/oakd_yolo_udp.py \
  --model ~/oak_host_test/weights.superblob \
  --udp-host 127.0.0.1 --udp-port 5005
```

Startup should print `UDP detections -> 127.0.0.1:5005`. To check reception
without moving the camera, run only `udp_detection_receiver` in the sourced
ROS container with `ROS_DOMAIN_ID=7`, then echo `/tnt_detection` from another
equally sourced terminal. Do not start a duplicate receiver if one is already
running. Expect `stream_alive: true`, `receiver_status: receiving`, and an
advancing sequence; `detected` may legitimately be false without a visible TNT.

### Alternative: replace an existing host copy

Back up the existing Pi script before replacing it with this local copy:

```bash
cp -n ~/oak_host_test/oakd_yolo_ondevice.py ~/oak_host_test/oakd_yolo_ondevice.py.before_udp
```

After transferring the new file to that directory, the original command still works:

```bash
cd ~/oak_host_test
source ~/oak_host_env/bin/activate
python -u oakd_yolo_ondevice.py --model ./weights.superblob
```

To enable UDP, add `--udp-host RECEIVER_IP --udp-port 5005`.
For a receiver sharing the Pi host's network namespace (for example, a Linux
Docker container started with `--network host`), use:

```bash
python -u oakd_yolo_ondevice.py --model ./weights.superblob --udp-host 127.0.0.1 --udp-port 5005
```

For Docker bridge networking, localhost only works if the container receiver's
UDP port is published on the host, such as `-p 5005:5005/udp`. The receiver must
bind to `0.0.0.0` inside that container. Otherwise use an address reachable from
the Pi host. Confirm the existing container network setup before choosing.

## Added functions and changes

- `parse_args`: accepts the optional destination and validates the UDP port.
- `make_detection_packet`: filters to valid TNT boxes, picks the highest-confidence
  target, and produces a Python dictionary. Bounds and centers are normalized
  to 0–1 in the detector image, so the future tracker need not assume 640 pixels.
- `UdpDetectionSender.__init__`: resolves the destination, opens a nonblocking
  IPv4 socket, and creates a unique ID for this sender run.
- `UdpDetectionSender.send`: converts the dictionary to UTF-8 JSON and sends one
  datagram. Each result gets a sequence number, including no-detection results.
  Socket errors are reported at most once every five seconds without stopping inference.
- `UdpDetectionSender.close`: releases the socket.
- `run`: creates the sender only when requested and ensures cleanup on exit.
- `run_pipeline`: sends each detection result after the existing terminal report.

## Message contract for the future ROS2 receiver

```json
{"version":1,"session_id":"example","sequence":0,"sent_time_unix":1800000000.0,"detected":true,"target":{"label":"Minecraft TNT","confidence":0.914,"bbox":{"xmin":0.4,"ymin":0.2,"xmax":0.6,"ymax":0.8},"center_x":0.5,"center_y":0.5}}
```

With no valid TNT detection, `detected` is false and `target` is null.
`center_x < 0.5` means left in the image; `center_x > 0.5` means right.
Servo direction must still be checked physically before enabling tracking.
The highest-confidence target can change between frames when multiple props appear.

UDP does not guarantee receipt or ordering. The receiver must validate messages,
reject old sequence numbers within a session, handle sender restarts, and expire
targets when messages stop arriving. Use a local monotonic receive timer for the
timeout. `sent_time_unix` is the send time, not camera capture time, and must not
be used to assume clock synchronization or image freshness. The existing camera
queues are unchanged; measure latency before hardware tracking.

## Local verification

```powershell
python -m unittest discover -s tools -p test_oakd_yolo_ondevice_udp.py
```

These tests mock DepthAI and use real loopback UDP. They verify selection,
normalization, invalid data rejection, explicit no-detection messages, sequence
numbers, socket-error handling, and disabled-by-default behavior. They do not
verify the camera, Pi-to-Docker networking, ROS2, or physical servo movement.
