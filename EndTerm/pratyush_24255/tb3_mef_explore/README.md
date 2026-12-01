# tb3_mef_explore

Multi-TurtleBot3 (burger) MEF-Explore for ROS 2 Jazzy + Gazebo Sim. See the chat message for run/test steps.

```
ros2 launch tb3_mef_explore mef_explore.launch.py stage:=1            # world + robots
ros2 launch tb3_mef_explore mef_explore.launch.py stage:=2            # + SLAM + Nav2
ros2 launch tb3_mef_explore mef_explore.launch.py stage:=3            # + comm graph + map merging
ros2 launch tb3_mef_explore mef_explore.launch.py stage:=4 n_robots:=1   # single robot, nearest-frontier
ros2 launch tb3_mef_explore mef_explore.launch.py stage:=5 r_comm:=4.0   # full MEF-Explore, 3 robots
```
