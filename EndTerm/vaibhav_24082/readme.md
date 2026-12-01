# Six-Wheel Mobile Robot with Sensor-Fusion-Based SLAM

A ROS 2-based six-wheel mobile robot developed with the goal of achieving reliable movement, mapping, and navigation using sensor fusion.

This project started with basic manual control of the robot and gradually developed into an autonomous robotics platform. During development, different approaches to SLAM were tested, including LiDAR-only and visual SLAM. Due to limitations observed with these approaches, a LiDAR–IMU sensor fusion technique using an Extended Kalman Filter (EKF) was implemented.

## Project Overview

The robot uses a six-wheel skid-steer drive system and is controlled through a joystick over Bluetooth. A Jetson onboard computer handles incoming commands and communicates with an Arduino Uno over serial, which generates the required motor-control signals.

For mapping and localization, the system combines data from:

- **RPLIDAR A1:** Provides 2D laser scan data.
- **MPU6050 IMU:** Provides accelerometer and gyroscope measurements.
- **RF2O Laser Odometry:** Estimates planar motion using LiDAR data.
- **Madgwick Filter:** Processes IMU measurements to estimate orientation.
- **Extended Kalman Filter (EKF):** Fuses LiDAR odometry and IMU estimates.
- **SLAM Toolbox:** Uses laser scans and filtered odometry for mapping and localization.

## Development Journey

The project was developed in multiple stages:

1. **Robot movement and control:** Established joystick-based control using Bluetooth, Jetson, Arduino Uno, and motor drivers.
2. **Motor driver improvements:** Initially used three motor drivers, but repeated driver failures led to a change to two higher-current motor drivers, one for each side of the robot.
3. **LiDAR-only SLAM:** Initially tested mapping using LiDAR alone, but robot movement and odometry drift affected mapping stability.
4. **Visual SLAM:** Tried an Intel RealSense camera for visual SLAM. However, inconsistent and jerky robot movement affected the results.
5. **Sensor fusion:** Implemented a LiDAR–IMU fusion approach using RF2O, the Madgwick filter, and the ROS 2 `robot_localization` EKF.
6. **Object detection:** Implemented object detection models on the camera. Connecting their output to the robot's navigation and decision-making system is part of future development.

## System Architecture

```text
             Joystick
                |
             Bluetooth
                |
              Jetson
                |
          Serial Communication
                |
           Arduino Uno
                |
           Motor Drivers
                |
          Six DC Motors


       RPLIDAR A1          MPU6050 IMU
            |                   |
       RF2O Odometry       Madgwick Filter
            |                   |
            +---------+---------+
                      |
                EKF Fusion
             (robot_localization)
                      |
              Filtered Odometry
                      |
                 SLAM Toolbox
                      |
                2D Occupancy Map
```

## Technologies and Tools

- ROS 2
- Python
- C++
- Ubuntu / Linux
- RPLIDAR A1
- MPU6050 (GY-521)
- Intel RealSense Camera
- NVIDIA Jetson
- Arduino Uno
- `robot_localization`
- RF2O Laser Odometry
- Madgwick Filter
- SLAM Toolbox

## Current Status

- [x] Six-wheel mobile robot assembly
- [x] Joystick-based Bluetooth control
- [x] Jetson-to-Arduino serial communication
- [x] Motor control using two higher-current motor drivers
- [x] LiDAR integration
- [x] IMU integration
- [x] LiDAR odometry using RF2O
- [x] IMU orientation estimation using Madgwick filter
- [x] LiDAR–IMU fusion using EKF
- [x] SLAM Toolbox integration
- [x] Camera-based object detection
- [ ] Integrate object detection with robot navigation
- [ ] Develop autonomous navigation and obstacle avoidance

## Documentation

The project report PDF is included in this repository. It explains the system architecture, development process, sensor fusion approach, implementation details, and integration challenges.

## Future Work

- Integrate object detection with the robot's navigation system.
- Implement autonomous navigation and obstacle avoidance.
- Improve localization and mapping reliability.
- Develop decision-making capabilities based on camera and LiDAR data.

---

**Note:** This project is being developed as part of a college engineering project, with a focus on learning ROS 2, robotics, sensor integration, and autonomous mobile robot systems.
