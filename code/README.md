# UR5e Vision-Guided Pick-and-Place in Simulation (ROS 2 Jazzy + Gazebo Harmonic)

Autonomous retail shelf pick-and-place using a UR5e manipulator, custom curved parallel gripper (`DetachableJoint` grasp lock), YOLOv8n 3D RGB-D perception, MoveIt 2 motion planning, and an `/order`-driven ROS 2 executive.

## Prerequisites
- Ubuntu 24.04 LTS, ROS 2 Jazzy, Gazebo Harmonic, MoveIt 2, `ur_simulation_gz`, `ur_moveit_config`, `ros_gz_bridge`
- Python packages: `pip install ultralytics opencv-python numpy`
- Trained YOLOv8n weights are bundled at `src/ur5e_shelf_pick/models/best.pt`.

## Launch Instructions

### Terminal 1 — Gazebo Simulation
```bash
source /opt/ros/jazzy/setup.bash
ros2 launch ur_simulation_gz ur_sim_control.launch.py \
  ur_type:=ur5e \
  description_file:=$HOME/ur5e_pick_place_ws/src/ur5e_shelf_pick/urdf/ur5e_gripper.urdf.xacro \
  world_file:=$HOME/ur5e_pick_place_ws/src/ur5e_shelf_pick/worlds/retail_shelf.sdf \
  launch_rviz:=false
```

### Terminal 2 — MoveIt 2 + RViz
```bash
source /opt/ros/jazzy/setup.bash
ros2 launch ur_moveit_config ur_moveit.launch.py \
  ur_type:=ur5e \
  launch_rviz:=true \
  use_sim_time:=true
```

### Terminal 3 — ROS-Gazebo Bridge, Camera TFs & YOLOv8n 3D Detector
```bash
source /opt/ros/jazzy/setup.bash
ros2 launch ~/ur5e_pick_place_ws/src/ur5e_shelf_pick/launch/bringup_pipeline.launch.py
```

### Terminal 4 — Pick-and-Place Executive
```bash
source /opt/ros/jazzy/setup.bash
python3 ~/ur5e_pick_place_ws/pick_and_place.py
```
*(Pass `--all` to run a one-shot pick of all detected shelf items without waiting for `/order`.)*

### Terminal 5 — Send an `/order`
Once Terminal 4 prints `Ready for /order!`, publish any subset or sequence of items (`red_box`, `blue_can`, `green_can`):
```bash
source /opt/ros/jazzy/setup.bash
ros2 topic pub -t 3 /order std_msgs/msg/String "data: 'blue_can, red_box, green_can'"
```
