# CSE180 final project workspace: Search the warehouse

Two C++ packages:

- `detector`: YOLOv4-tiny (Darknet, COCO) through OpenCV dnn. Subscribes to
  `rgbd_camera/image`, publishes people as `vision_msgs/Detection2DArray` on `detections`
  (image header copied). Parameter `threshold` (default 0.4). Model files in
  `detector/models/`.
- `search`: MRTP `Navigator` visits 25 waypoints with a 360 deg spin at each, turns detections
  into map points (depth image + pinhole model + TF2 at the image stamp), merges them
  (M = 0.6 m), publishes `people_markers` (`visualization_msgs/MarkerArray`), returns
  to the start and prints the people found.

Depends on the MRTP `navigation` and `gazeboenvs` packages (overlay), `vision_msgs`,
`cv_bridge` and OpenCV (all in the course Docker image).

## Build

```bash
source /opt/ros/jazzy/setup.bash
cd <MRTP>/MRTP && colcon build --packages-select gazeboenvs navigation
source <MRTP>/MRTP/install/setup.bash
cd <this folder> && colcon build
source install/setup.bash
```

## Run (three terminals, each with both overlays sourced)

```bash
ros2 launch gazeboenvs tb4_warehouse.launch.py use_rviz:=True
ros2 run detector detector --ros-args -p use_sim_time:=true
ros2 run search search --ros-args -p use_sim_time:=true
```

In RViz add the `/people_markers` MarkerArray display.
