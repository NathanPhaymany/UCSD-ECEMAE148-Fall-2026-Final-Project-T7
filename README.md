# Search and Destroy

**UC San Diego · ECE/MAE 148 · Fall 2026 · Team 7**

Place a Minecraft TNT block somewhere in the room, and our car has to find it. An OAK-D Lite camera sweeps on a motorized mount while a YOLO detector looks for the prop. Once the car confirms a sighting, it centers the camera, estimates which way to steer, and approaches. In the final demonstration, the car makes contact with the block to “defuse” it.

![Team 7 robocar beside the Minecraft TNT prop](docs/media/tntAndCar.png)

The camera can turn independently of the front wheels. That gives the car a way to search while parked, but it also creates the central engineering problem of this project: **a block centered in the camera image can still be off to one side of the car.**

[Watch the long-distance demonstration](https://www.youtube.com/watch?v=8UWg26bISOs) · [Read the ROS 2 package guide](src/search_and_destroy/README.md)

## Demonstrations

| Recording | What to watch for |
|---|---|
| [Search and scanning phase](https://www.youtube.com/watch?v=HQxwOTaguds) | Watch the camera mount. The servo sweeps the room, then makes smaller corrections once the detector finds the TNT. |
| [Long-distance run](https://www.youtube.com/watch?v=8UWg26bISOs) | Follow the transition from search to approach. The block initially occupies a small part of the image and grows as the car closes the distance. |
| [Short-distance run](https://www.youtube.com/watch?v=KgaWhEhX6eg) | Compare the shorter approach with the long-distance run. The car has less travel in which to correct its heading. |
| [Elevated TNT run](https://www.youtube.com/watch?v=7ZWMHftXgkY) | The prop is raised above the floor, giving the detector a different view from the ground-level trials. |

## The team

| Team member | Department |
|---|---|
| Nathan | Mechanical and Aerospace Engineering |
| Jackson | Mechanical and Aerospace Engineering |
| Drew | Electrical and Computer Engineering |
| Koki | Electrical and Computer Engineering |

## How the car finds the block

1. **Search.** The car starts stationary while an Arduino UNO R4 Minima moves the camera through a horizontal sweep. The Arduino acknowledges each pan command, and the servo node publishes the camera angle relative to the chassis.
2. **Confirm.** A promising detection pauses the sweep. The controller waits for the camera to settle and checks additional frames before committing to the sighting. This verification step helped address inconsistent recognition on the Pi.
3. **Align.** The tracker uses the horizontal center of the bounding box to decide how far to pan. Once the prop is centered, the controller combines its position in the image with the camera’s pan angle to estimate the bearing relative to the car.
4. **Approach.** The VESC controls propulsion and chassis steering. The controller uses the fraction of the image covered by the bounding box as a distance cue and adjusts steering authority as the block gets closer. If alignment is lost, the car pauses for the camera to correct. Sustained target loss returns it to scanning.
5. **Finish.** The ROS 2 action uses a configured bounding-box area to recognize arrival. The final demo includes a brief contact phase. The reported action result comes from the controller; the car has no contact sensor to independently verify that it touched the prop.

## What runs where

The robot runs **ROS 2 Jazzy inside Docker on a Raspberry Pi 5**. YOLO inference runs on the OAK-D Lite. The detector can publish directly from inside the container, or a Pi-host process can send detections to a ROS receiver over UDP.

```text
OAK-D Lite → YOLO bounding box ───────────────┐
                                              ↓
Arduino → camera angle → ROS 2 search and approach action
                              │                 │
                              ↓                 ↓
                       Camera pan command   /movement/request
                              │                 │
                              ↓                 ↓
                         Arduino servo     Movement node → /cmd_vel → VESC
```

The camera pan servo and the chassis steering servo do different jobs. The first keeps the prop in view. The second changes the vehicle’s heading. The `/search_tnt` action coordinates both and reports its phase, target bearing, and detection confidence.

## What we learned on the car

**Detection took seven model iterations.** We trained for a single class, the Minecraft TNT prop, and used lower-resolution inputs to keep inference practical. Training augmentations included tiling, brightness changes, blur, mosaic, hue shifts, and affine transforms. On the robot, checking several observations before pursuing a candidate was as important as getting a confident first detection.

**Bounding-box area was a useful distance cue.** A larger box generally meant the car was closer to the same prop. That gave us an image-based arrival threshold and a way to vary steering with proximity. The estimate depends on how much of the prop is visible, so reacquiring a partially visible block close to the camera can change the estimate abruptly.

**Camera power affected the whole system.** During testing, the OAK-D could appear on USB, start its pipeline, and then disconnect. From ROS, this looked like a detector that had gone quiet. Checking the Pi’s USB device list and kernel logs helped us distinguish a camera disconnect from a detector receiving frames with no TNT in view.

**Continuous tracking remained an open problem.** Camera delay made it difficult to correct pan while the chassis was moving. The demonstrated approach pauses for camera corrections. With another week, we would work on continuous tracking during motion, obstacle avoidance, and LiDAR mapping. LiDAR was part of the original plan, but its latency and power demands kept it out of the demonstrated navigation loop.

## Where to start in the repository

| If you want to understand… | Start here |
|---|---|
| How to build the workspace and bring up the robot | [Search and Destroy package guide](src/search_and_destroy/README.md) |
| What a search goal, feedback message, and result contain | [SearchTnt action definition](src/search_and_destroy_interfaces/action/SearchTnt.action) |
| How the complete system is launched | [Search action launch file](src/search_and_destroy/launch/tnt_search.launch.py) |
| How the controller switches between scanning, alignment, and approach | [Action server](src/search_and_destroy/search_and_destroy/tnt_search_action.py) |
| How to study camera behavior with the chassis stationary | [Camera-only launch](src/search_and_destroy/launch/tnt_scan_stage_v2.launch.py) and [scan controller](src/search_and_destroy/search_and_destroy/tnt_scan_stage_v2.py) |
| How camera angle and box area affect steering | [Approach calculations](src/search_and_destroy/search_and_destroy/tnt_approach.py) |
| How detections get from the OAK-D into ROS | [Model files](model/), [direct detector](src/search_and_destroy/search_and_destroy/tnt_detection.py), and [host UDP guide](tools/OAK_UDP.md) |
| Which hardware drivers came from the course platform | [UCSD Robocar packages](src/ucsd_robocar_hub2/) |

## Final presentation

[View Team 7’s final presentation on Google Slides](https://docs.google.com/presentation/d/1QXBeViQw7yIiiOkfd43yVDiZRJPPQjEZg_CUEyH47tA/edit?usp=drivesdk)