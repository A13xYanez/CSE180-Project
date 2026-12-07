# CSE 180 Final Project: Search the Warehouse

Team: Sean Grant, Alex Yanez, Diana Munoz

Two C++ nodes. `detector` runs a pretrained person detector on the camera image and
publishes `vision_msgs/Detection2DArray`. `search` drives through 25 hardcoded waypoints
with the MRTP `Navigator`, turns each detection into a map point (depth image + pinhole
model + TF2), merges repeated sightings, shows them as RViz markers, and prints the final
list after driving back to the start.

## 1. Exploring the system (step 3)

- **Topics:** colour `/rgbd_camera/image` and depth `/rgbd_camera/depth_image`
  (`sensor_msgs/Image`), calibration `/rgbd_camera/camera_info` (`sensor_msgs/CameraInfo`).
  Both images are 320 x 240 at 10 Hz in frame `oakd_rgb_camera_optical_frame`; colour is
  `rgb8`, depth is `32FC1`.
- **Calibration:** `k = [fx 0 cx; 0 fy cy; 0 0 1]`: fx = k[0] = 221.77, cx = k[2] = 160,
  fy = k[4] = 221.77, cy = k[5] = 120 (horizontal FOV 71.6 deg). A pixel (u, v) with depth
  d becomes **X = (u - cx) d / fx, Y = (v - cy) d / fy, Z = d** in the optical frame.
- **Optical frame:** `tf2_echo base_link oakd_rgb_camera_optical_frame`: translation
  (-0.06, 0, 0.244), RPY (-90, 0, -90) deg. Optical **z = forward** (robot x), **x = right**
  (robot -y), **y = down** (robot -z). It follows the image (u right, v down, depth along
  the view), so the pinhole equations need no extra signs; this is the ROS convention for
  optical frames, unlike the x-forward body frame.
- **Depth:** metres (float32); nothing in range = **+inf**.
- **Nav2 actions:** navigate_to_pose, navigate_through_poses, follow_waypoints,
  follow_path, compute_path_to_pose, compute_path_through_poses, compute_route,
  compute_and_track_route, follow_gps_waypoints, smooth_path, spin, backup,
  drive_on_heading, wait, assisted_teleop, dock_robot, undock_robot. We use
  `SetInitialPose`, `WaitUntilNav2Active`, `GoToPose`, `Spin`, `IsTaskComplete`, `GetResult`.
- **People:** "Person 1 - Standing" at **(1, -1)**, "Person 2 - Walking" at **(-12, 15)**.

## 2. Waypoints

![Waypoints](waypoints.png)

_Orange: the 25 waypoints in visiting order (lines show the order; Nav2 plans the real
path). Blue: 6 m around each waypoint. Green stars: the two default people._

Every open area should be within about **6 m** of a waypoint, our measured detector range
(section 3) with margin. The camera sees only 72 deg, so the robot does a **full 360 deg
`Spin`** at each waypoint. The tour covers the four south aisles (two points each), the
open middle band (four points, seen from 3-4 m because localization is weakest there),
the area between the north racks, the north strip, the walled north-west pocket and the
strip behind the low south-east shelf (added after a failure, section 6). Each point is at
least 1.1 m from obstacles on the map, and the order avoids backtracking.

## 3. Detector

**YOLOv4-tiny** (Darknet, COCO) through **OpenCV dnn in C++**. YOLOv8n exported to ONNX
does not load in the container's OpenCV 4.6; Darknet models load natively and need no
Python. We keep class "person", apply NMS (0.4), copy the image header into the message,
and run at 5 Hz on the newest frame (at 10 Hz it fell seconds behind the camera). Input
608 x 608: on the small 320 x 240 image it detects farther than 416.

**Threshold 0.4.** We placed the robot facing each person at known distances:

| distance | 3 m | 5 m | 7 m | 8 m | 9 m |
|---|---|---|---|---|---|
| person 1, front | 0.93 | 0.77 | 0.40 | 0.48 | 0.49 |
| person 1, side | 0.90 | 0.68 | 0.98 | 0.88 | 0.90 |
| person 2 | 0.99 | 0.99 | 0.94 | 0.98 | 0.82 |

At 10 empty viewpoints the best "person" score was 0.00, so 0.4 keeps almost every real
detection with a wide margin. Reliable up to about **8 m**; we plan with 6 m.

## 4. From a box to a map point

(1) Depth image with the same stamp as the colour image. (2) Depth = lower quartile of the
valid pixels in a torso window (middle 40% of the box width, 20-50% down): skips low
obstacles in front of the legs and the wall behind a side-on person. (3) Pinhole model at
the box centre. (4) TF2 `lookupTransform("map", optical frame, image stamp)`: the camera
pose when the photo was taken, since the robot is often turning. (5) Skip points beyond
7 m and boxes cut by the image edge. (6) The top of the box must be >= 1.2 m above the
floor (removed a folding chair YOLO called "person"). (7) **Merge:** within M = 0.6 m of a
known person = same person (running average), else a new person. A person counts after
**3 detections**. When reporting, confirmed people closer than 2M = 1.2 m are combined:
AMCL errors of ~0.5 m in the open middle split one person into two nearby clusters.

## 5. Results in the default world

| person | true position | estimate | detections | error |
|---|---|---|---|---|
| Person 1 - Standing | (1.00, -1.00) | (1.35, -0.91) | 20 | 0.36 m |
| Person 2 - Walking | (-12.00, 15.00) | (-11.93, 15.09) | 138 | 0.11 m |

Both found, **no false positives**; the tour takes about 20 minutes. Person 1 is harder:
it stands in the open middle where the lidar sees few nearby walls (weaker AMCL) and a low
barrier hides it from the south. With the true pose given to AMCL our geometry alone was
0.07-0.21 m off, so most of the remaining error is localization.

## 6. Extra people, a failure and its cause

We added three Fuel people: one against the end of a south rack (partly hidden), one
between the north racks, one in the south-east corner behind the low shelf at y = -21.
**Failure: with our first 24 waypoints the corner person was never detected.** It is
within 5 m of waypoint (11, -19), but the shelf blocks the view and no other waypoint sees
behind it: distance circles ignore line of sight. Fix: a waypoint at (11.5, -23).

| person | true | first plan (24 wp) | final (25 wp) | error |
|---|---|---|---|---|
| default 1 | (1.0, -1.0) | (1.39, -0.94) | (1.26, -0.77) | 0.35 m |
| default 2 | (-12.0, 15.0) | (-11.95, 15.03) | (-12.04, 15.00) | 0.04 m |
| partly hidden | (-0.3, -4.5) | (-0.13, -4.45) | (-0.17, -4.92) | 0.44 m |
| north racks | (8.0, 16.0) | (7.82, 15.89) | (7.85, 15.88) | 0.19 m |
| SE corner | (13.5, -23.5) | **missed** | (13.49, -23.14) | 0.36 m |

All 5 found, no false positives. A person where no waypoint can see is still missed: the
search is only as good as the plan.
