
# Introduction to ROS SS2025 – Project Autonomous Driving - Group 20
This is the repo for group project autonomous driving of group 20 the lecture **Introduction to ROS** in summer semester 2025.
See our report [here](docs/i2ros_25_group20_report.pdf).

## Overview 
### Rosgraph of the whole workspace:
![ROS Graph Overview](docs/figures/rosgraph.png)
### Assignments of Tasks and used external packages
![Tasks Table](docs/figures/assignment_table.png)

###  Completed Tasks
In this project, we are fulfilling all the requirements and without the help of semantic camera:

- ✅ Successfully working perception pipeline 
- ✅ Successfully working path planning 
- ✅ Successfully working trajectory planning 
- ✅ Successfully avoiding other cars
- ✅ Successfully stopping/driving at street lights
- ✅ Time to complete the mission ~570s
- ✅ Solving the problem **without using a semantic camera** (Use yolov8-model to detect the state of traffic lights.)


## Repository Structure
This repository contains several ROS packages organized by functionality:

- **`perception/`** 
  - `perception_pkg/` - Package about processing depth images to occupancy maps.
    - `octomap_ply_exporter` - Export the occupancy grid from octomap as PLY/BT file.
  - `yolov8_ros/` - Traffic light detection using YOLOv8
    - `yolov8_trafficLight_ros.py` - Detects traffic light states and calculates distances
  - `perception_msgs/` - Custom message definitions for perception data
  - `save_images/` - RGB-Image saving utilities for data collection

- **`state_machine/`** 
  - `state_machine_v2.py` - State machine with traffic light decision logic including signal deboucing

- **`planning/`** - Path and trajectory planning
  - `waypoint_manager/` - Waypoint management system
    - `waypoint_manager_server` - Provides waypoint services to other nodes
    - `waypoint_manager_client` - Requests and manages waypoints
  - `waypoint-global-planner/` - Global path planning
    - `waypoint_global_planner` - Custom global planner plugin for move_base
  - `my_car_2dnav/` - 2D navigation stack configuration for move_base with TEB local planner

- **`dummy_controller/`** - Vehicle control interface
  - `dummy_controller_node` - PID-based vehicle controller that translates cmd_vel commands to Unity VehicleControl messages, implements Ackermann steering model and integrates with state machine for DRIVE/STOP/FINAL states

- **`simulation/`** - Unity-based simulation environment
  - Contains launch files, configuration scripts, and Unity integration logic
  - `odometry_simulator_node` - Converts Unity ground truth pose/twist to noisy ROS odometry messages with configurable Gaussian noise, publishes /odom topic and TF transforms


Additionally, the YOLOv8 training process is supported by the following folders:
- **`yolov8_traffic_model/`** - Training environment and dataset for the YOLOv8 model
  - `create_empty_label_files.py` - Complete the labels for negative samples (in scenes without traffic lights)
  - `dataset_split.py` - Split the dataset into training and validation sets with an 8:2 ratio
  - `training_yolov8.py` - YOLOv8 training code

## Getting Started
### System Requirements
-**Operating System**: Ubuntu 20.04 (either natively installed or via Windows Subsystem for Linux - WSL)

-**ROS Version**: ROS Noetic

-**Required Tools**:
  - Standard ROS tools: `catkin`, `roscore`, etc.
  - Git
  - *Git LFS* (Large File Storage – required for downloading Unity binaries and large assets)
    To install Git LFS, run:
    
    ```bash
    sudo apt install git-lfs
    git lfs install
    ```
### Dependencies Installation
- Clone the repository
```shell
git clone https://gitlab.lrz.de/00000000014A0724/intro2ros_25_group20
cd intro2ros_25_group20
```

- Run the sh file to install all Prerequisites packages
```shell
chmod +x requirements.sh
./requirements.sh
```

### Running the Simulation
- Run the Setup Script
The script ensures that required simulation files and scripts are executable:
```bash
bash src/setup_script.sh
```

- Build the Workspace
```bash
catkin build
```
Upon successful build, `devel`, `build` and `logs` will be automatically generated in your workspace.

- Launch the Simulation
```bash
source devel/setup.bash
roslaunch simulation simulation.launch
```

### (Optional) Export the voxel grid as .bt and .ply files
When the simulation is running, you can turn on another terminal and type this command to get .bt and .ply file of the current map.
You can also turn the paramter `auto_export` in launch file `octomap_ply_exporter.launch` to True to export maps every time. But this is strongly not recommended because this will cause great lag.
```bash
rosservice call /export_octomap_ply
```
Read the message output on the terminal to check your exports.You can do this to visualize the .bt file in rviz:
1. Open a terminal and run:
```bash
roscore
```
2. Open another terminal to load the .bt file:
```bash
rosrun octomap_server octomap_server_node /path_to_bt/
```
3. Visualize it in rviz. Choose Add by topics and add `MarkerArray`. Then you can see the colorful grids like the figure below.
```bash
rviz
```
![Occupancy grids](docs/figures/voxelgridmap.png)

## The Project Assignment
The detailed task description and submission requirements are available in the project PDF uploaded to Moodle. Please review that document carefully.

## Support
If you encounter issues or have questions, please reach me via [my e-mail](mailto:jiaming.zhang@tum.de). I would love to help as much as I could :).


