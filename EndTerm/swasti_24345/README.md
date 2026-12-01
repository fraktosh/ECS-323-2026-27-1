# Sliding mode control and applications
Course: ECS323 Control Systems End-semester Project Evaluation
***By Swasti(24345) and Ishaan(24409)***
<br>
## Overview
In this project, we model the nonlinear dynamics of a 2DOF manipulator arm and implement sliding mode control, boundary layer SMC, and super twisting SMC in MATLAB. This is accompanied by a 2D kinematic rendering of the arm with different implementations comparing their trajectory-tracking performance.
### SMC
This project attempts to understand the function and applications of Sliding Mode Control. Sliding Mode Control (SMC) is a nonlinear method of robust control that forces a system to "slide" along a plane, called the sliding plane. The implementation of SMCs is carried out through the use of some standard parameters such as: x_d : the desired trajectory e : error between the desired reference and the actual output s : the sliding plane, which is expressed as a function between two errors. 
### Chattering
An ideal SMC, the control law uses a switching function, -n*sign(s), for example. This is used to force trajectories on s=0 in finite time. Chattering arises due to 
1. Discontinuous switching with high gain for robustness
2. Disturbances causing late reversal. (actuator lag, sensor noise etc.)

Chattering is not desirable because it causes actuator wear, undesirable vibrations and excessive heat loss.
### Solutions
There are several solutions to mitigate chattering. We have implemented two of these in our project.
1. Boundary layer SMC
2. Higher order SMC (super twisting algorithm)
## Repo structure
```
swasti_24345/
├──README.md
├──control_manip.m
└──Project Report.pdf
```
## How to run
**Requirements:** MATLAB (R2023b or later)
<br>
Open the folder in MATLAB and run `control_manip.m`
