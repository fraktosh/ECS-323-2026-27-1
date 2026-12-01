# Multi-Robot MEF-Explore using ROS 2 and Gazebo

## 1. Project Overview

This project implements autonomous multi-robot exploration using three TurtleBot3 Burger robots in a simulated indoor environment.

The system uses ROS 2 Jazzy, Gazebo Sim 8, SLAM Toolbox, Nav2, and a Multi-Robot Entropy Field (MEF) exploration strategy.

The objective is to explore an unknown environment, build maps, share mapping information, and coordinate exploration while considering communication constraints.

## 2. System Architecture

- Gazebo: robot and environment simulation.
- ROS-Gazebo Bridge: communication between Gazebo and ROS 2.
- SLAM Toolbox: individual robot mapping.
- Nav2: path planning and navigation.
- Communication Manager: robot positions and communication connectivity.
- Map Merger: combines individual maps.
- MEF Explorer: entropy-based exploration goal selection.

The implementation is provided in the tb3_mef_explore ROS 2 Python package.

## 3. Software Requirements

Tested environment:
- Ubuntu 24.04 (WSL2)
- ROS 2 Jazzy
- Gazebo Sim 8
- TurtleBot3 Burger
- Nav2 and SLAM Toolbox
- Python 3, NumPy, SciPy and PyYAML

Required ROS packages include turtlebot3_gazebo, turtlebot3_description, ros_gz_sim, ros_gz_bridge, nav2_bringup and slam_toolbox.

## 4. Workspace Setup

Place the tb3_mef_explore package inside the src directory of a ROS 2 workspace.

Build the package using:

    source /opt/ros/jazzy/setup.bash
    cd ~/mef_ros2_ws
    colcon build --symlink-install
    source install/setup.bash
    export TURTLEBOT3_MODEL=burger

## 5. Running the Simulation

The launch file supports five stages:

| Stage | Function |
|---|---|
| 1 | Gazebo world and robot spawning |
| 2 | SLAM Toolbox and Nav2 |
| 3 | Communication manager and map merger |
| 4 | Nearest-frontier exploration |
| 5 | Full MEF-Explore strategy |

Launch the three-robot system:

    ros2 launch tb3_mef_explore mef_explore.launch.py stage:=5 n_robots:=3 spawn:="-2.0,-1.0;-2.0,-1.5;-2.0,1.0"

The robots use namespaces /tb3_1, /tb3_2 and /tb3_3. The default simulated environment is the TurtleBot3 House world.

## 6. Visualisation

RViz2 can be used to visualise:
- Individual robot laser scans
- Robot positions and coordinate frames
- Individual SLAM maps
- The merged occupancy-grid map
- Navigation and exploration activity

The merged map is published on the /merged_map topic.

