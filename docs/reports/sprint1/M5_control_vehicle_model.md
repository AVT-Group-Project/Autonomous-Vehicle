# M5 Control & vehicle model: Sprint 1 report

Date: 10 December 2026 (Sprint 1, 11 to 17 December)

| Squad | M5 Control & vehicle model |
| --- | --- |
| Sub-group master | Akshay Christopher |
| Members | Akshay Christopher, Akshay MM |
| Project master | Sourav V P |
| Sprint | 11 to 17 December 2026 |

M5 is the squad that actually moves the car. We own the vehicle model and the controllers for speed and steering, plus a safe stop that can override everything else. This sprint we want the car to follow a path at a set speed and stop when told to.

On responsibilities: the GitHub repository and the final tool list were done by Sourav as project master, after consulting the sub-group masters, and he is making sure the whole team runs the same toolchain. I (Akshay Christopher) handle the M5 report and documents.

## Tools used

Same as the rest of the team. Ubuntu 22.04 or WSL2, ROS 2 Humble, Gazebo Fortress with ros\_gz, RViz2, rqt and rosbag2, robot\_localization, slam\_toolbox, Nav2, OpenCV, OpenStreetMap for the world, and Docker for setup. We will mostly use Python 3 (rclpy), Nav2's controller ideas, and the CAD and URDF files of the car (CadQuery, FreeCAD, xacro) for the vehicle parameters. Code goes on the `m5-control` branch of [AVT-Group-Project/Autonomous-Vehicle](https://github.com/AVT-Group-Project/Autonomous-Vehicle).

## Tasks

Akshay MM (due 15 Dec)

- Write down the vehicle parameters from the URDF and CAD: wheelbase, track width, wheel radius, steering limit, top speed.
- Write the kinematic bicycle model we will use.
- Make a PID speed controller using the speed from `/odom`, and plot its step response.

Akshay Christopher (due 16 Dec)

- Pure pursuit steering controller that follows a list of waypoints, tested on the test track waypoints.
- Safe stop node: brings the car to zero speed when something is published on an emergency stop topic, or when an obstacle is closer than a set distance.

## Done criteria for M5

- The parameter sheet matches what is in the URDF (no mismatched wheelbase or wheel size).
- Asked for 2 m/s, the car settles within about 0.2 m/s of it, without big overshoot.
- On the test track the car follows the waypoints with a tracking error below about 0.5 m on the straights, and we have logged the error for the corners too.
- The safe stop works every time in at least five tries, and we have measured the stopping distance.
- Our nodes publish only on `/cmd_vel`, as agreed in the interface document, and are merged into `main`.

In the review on 17 December we will show the car lapping the test track on our controllers and then trigger the safe stop. If the route world from M1 is ready, we will also try the stretch from KE Block towards Lakeside.
