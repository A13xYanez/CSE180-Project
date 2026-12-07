# Final project demo prep: Search the warehouse

These notes are for us, not for submission. They cover what to run during the demo and
what the TA will probably ask. The handout says we will be asked to explain three things:
**(1) why the optical frame is oriented the way it is, (2) why we use the transform at the
image's timestamp, (3) what the merge rule does when two people stand close together.**
Know those three cold.

---

## 1. How to run it (in the order to type it)

Each terminal: `docker exec -it cse180proj bash` first (container mounts the project at `/MRTP`).

```bash
# terminal 1: build once
source /opt/ros/jazzy/setup.bash
cd /MRTP/MRTP && colcon build --packages-select gazeboenvs navigation
cd /MRTP/CSE180 && source /MRTP/MRTP/install/setup.bash && colcon build

# terminal 1: simulation (+ RViz to watch the markers)
source /MRTP/MRTP/install/setup.bash
ros2 launch gazeboenvs tb4_warehouse.launch.py use_rviz:=True

# terminal 2: detector
source /MRTP/MRTP/install/setup.bash && source /MRTP/CSE180/install/setup.bash
ros2 run detector detector --ros-args -p use_sim_time:=true

# terminal 3: search
source /MRTP/MRTP/install/setup.bash && source /MRTP/CSE180/install/setup.bash
ros2 run search search --ros-args -p use_sim_time:=true
```

In RViz: **Add -> By topic -> /people_markers (MarkerArray)**. Red cylinders appear as
people get confirmed, with a label "person k (n)" where n = number of detections.

To see the browser view of Gazebo/RViz: `docker run -d --rm --net=host --name=novnc ghcr.io/ucmercedrobotics/docker-novnc`
then open http://localhost:8080/vnc.html.

At the end the search node drives back to the start and prints:
```
people found:
  person 1: (x, y) from N detections
```

A full tour takes about 19 minutes (25 waypoints + a full 360 deg spin at each).

---

## 2. The pipeline in one breath

camera image -> **detector** (YOLOv4-tiny, OpenCV dnn, C++) -> `/detections`
(`vision_msgs/Detection2DArray`, header copied from the image) -> **search**:
1. find the depth image with the **same timestamp** as the colour image,
2. take a robust depth inside the box (lower quartile of the torso window),
3. pixel + depth -> 3D point in the **camera optical frame** (pinhole model),
4. TF2: optical frame -> `map` **at the image timestamp**,
5. sanity checks (range <= 7 m, top of the person >= 1.2 m),
6. merge with the people already found (M = 0.6 m, running average),
7. report: only people with >= 3 detections; confirmed people closer than 1.2 m (2M)
   are combined into one when we report/draw them,
8. publish markers (RViz).

Navigation: MRTP `Navigator` -> `GoToPose` to each hardcoded waypoint, then `Spin(2*pi)`
to look all around, then `GoToPose` back to the start pose.

---

## 3. The three questions they WILL ask

### Why is the optical frame oriented differently?
- Optical frame axes: **z forward (out of the lens), x right, y down.**
  Robot frame (`base_link`): x forward, y left, z up.
- It follows the image: pixel u grows to the right and v grows downward, so x right /
  y down make the pinhole equations line up directly:
  `u = fx * X/Z + cx`, `v = fy * Y/Z + cy`. z is the viewing direction (depth).
- This is the standard computer-vision / ROS convention (REP 103 "_optical" frames).
- `tf2_echo base_link oakd_rgb_camera_optical_frame` gives RPY (-90 deg, 0, -90 deg):
  optical z = base x, optical x = -base y, optical y = -base z.
  Translation (-0.06, 0, 0.244): camera is 6 cm behind the centre and 24 cm up.
- We never rotate it by hand: TF2 knows that transform, we just look it up.

### Why use the transform at the image timestamp (not the latest)?
- The robot keeps moving/turning while the network runs (the detector takes ~0.1-0.2 s
  per frame and only runs at 5 Hz). By the time a detection arrives, the robot has moved.
- During a spin the robot turns ~1 rad/s: 0.2 s of delay = ~11 deg of rotation.
  At 5 m that puts the person about **1 m sideways** in the wrong place.
- The image header stamp is when the photo was taken; `lookupTransform("map", frame,
  stamp)` gives where the camera was **at that instant**. That is why the detector
  copies the image header into the detection message.
- Same reason the depth image is matched by stamp: colour and depth must be from the
  same instant.

### What does the merge rule do when two people stand close together?
- New detection within M = 0.6 m of an existing person -> treated as the same person,
  position becomes the running average; otherwise a new person is created.
  After an update, if two estimates drift within 0.6 m of each other they are merged.
- **Two real people closer than 0.6 m are merged into ONE person**, reported roughly
  between them (weighted by how often each was seen). Known limitation: we undercount.
- On top of that, when we *report*, confirmed people closer than 1.2 m (2M) are combined.
  So **two real people up to ~1.2 m apart are reported as one**. Beyond 1.2 m they stay
  separate.
- Why we accepted that: in the open middle of the warehouse AMCL can be off by ~0.5 m
  (sparse walls for the lidar; the robot spins in place a lot and the wheels slip). One
  person seen from two sides then came out as two estimates ~0.9 m apart, i.e. a
  **false positive**. Graded worlds punish false positives, and people standing within
  a metre of each other seemed less likely than that. Smaller M/2M -> duplicates;
  larger -> close people merge. It is a trade-off, say so.

---

## 4. Other questions to be ready for

**Pinhole back-projection** (camera_info: `k = [fx 0 cx; 0 fy cy; 0 0 1]`, here
fx = fy = 221.77, cx = 160, cy = 120, image 320x240):
`X = (u - cx) * d / fx`, `Y = (v - cy) * d / fy`, `Z = d`. Field of view =
2*atan(160/221.77) = 71.6 deg.

**Why not one pixel of depth?** A single pixel at the box centre can hit the wall behind
(people are thin, especially side-on) or something in front. We take the 25th
percentile of the valid pixels in the torso window (middle 40% of the width, 20-50% down
the box). Torso: skips low obstacles in front of the legs. Lower quartile: the person is
the closest thing in that window, so background pixels (larger depth) are ignored.

**Depth image:** 32FC1, metres. Nothing in range -> **+inf** (we skip non-finite values).

**Why YOLOv4-tiny and not YOLOv8?** The container has OpenCV 4.6. Its dnn module can't
load a YOLOv8 ONNX export (shape assertion error), but loads Darknet YOLOv4-tiny
natively. Keeps everything in C++, no Python, no extra installs.

**Threshold 0.4:** we measured: true people score 0.4-0.99 out to ~8 m; on 10 empty
viewpoints around the warehouse the best "person" score was 0.00. 0.4 keeps almost all
real detections with margin. The input size is 608 (better range than 416 on a small
320x240 image).

**False positives** are handled 4 ways: score threshold 0.4, the height check (top of the
box must be >= 1.2 m above the floor; a folding chair was detected as a person in an early
run, its top is ~0.9 m), >= 3 detections to count, and combining clusters < 1.2 m apart
(duplicates of one person caused by AMCL error).

**How accurate is it?** Default world (final code): person 1 0.36 m off, person 2
0.11 m off, no false positives. Five-person test: all 5 found within 0.44 m, no false
positives (the corner person was missed until we added waypoint 7, see report section 6). With the robot's true pose given to AMCL, the geometry alone is 0.07-0.21 m
off; the rest is AMCL localization error.

**Why does the detector run at 5 Hz?** At 10 Hz the 608x608 network fell behind the camera:
detections were up to 4 s old, older than the depth images we kept, so they were dropped.
Now the image callback just stores the newest frame and a 5 Hz timer runs the network.

**Waypoints:** 25 hardcoded, chosen on the map so every open area is within ~6 m of a
waypoint (detector range with margin); a 360 deg spin at each because the camera only
sees 72 deg. Covers the 4 aisles (2 points each), the middle band (4 points, closer
together because AMCL is weakest there), between the north racks, the north strip and
the walled north-west pocket. Each point is >= 1.1 m from obstacles so Nav2 can reach it.

**Why the startup wait?** The MRTP Navigator sends the initial pose once and waits for
AMCL to answer; if it is sent before AMCL is running it is lost and the program hangs.
We wait for the map->base_link transform first.

**Why not subscribe to odom?** We don't need it: TF gives everything (map->odom from AMCL,
odom->base_link from the simulator). Odometry also drifts a lot after many spins; AMCL
corrects it against the map.

**C++ style:** function-style nodes like the labs (globals above main, plain callbacks).
The only class we use is MRTP's `Navigator`.

---

## 5. Live demo checklist
- [ ] Container running, both workspaces built, novnc open
- [ ] Sim + RViz up, robot localized (green arrows on the robot in RViz)
- [ ] Start detector, then search; point out the "waypoint k/23" messages
- [ ] Show a marker appearing in RViz when a person is confirmed
- [ ] If time: add a person from Gazebo's resource spawner (Fuel "Standing person")
- [ ] Final printed list vs true positions: (1, -1) and (-12, 15)
- [ ] Be ready to show the failure story: corner person behind the low shelf was missed
      with 24 waypoints (line of sight!), found after adding (11.5, -23)
