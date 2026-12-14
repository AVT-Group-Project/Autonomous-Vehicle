# M3 Localization & mapping: Sprint 1 report

Date: 10 December 2026 (Sprint 1, 11 to 17 December)

Sub-group master: Saiful | Members: Saiful, Hrishikesh, Athulkrishna | Project master: Sourav V P

## 1. Our part of the project

M3 works out where the car is and builds the map that the rest of the stack drives on. That means fusing GNSS, IMU and wheel odometry, and making a LiDAR map of our route segment: KE Block, past Lakeside, through the RBS Roundabout, to the Main Gate.

Sourav, as project master, set up the GitHub repository and finalised the tools with the sub-group masters, and he is making sure we all have the same toolchain. I am responsible for this report and for keeping the M3 documents updated.

## 2. Tools

The toolchain is common to all five squads.

| What | Tool |
| --- | --- |
| OS | Ubuntu 22.04 / WSL2 |
| ROS | ROS 2 Humble, RViz2, rqt, rosbag2 |
| Simulation | Gazebo Fortress + ros\_gz |
| Our main packages | robot\_localization (EKF, navsat\_transform), slam\_toolbox, nav2\_map\_server |
| Others in the team use | OpenCV, cv\_bridge, Nav2, CadQuery, FreeCAD |
| World | OpenStreetMap + osm\_to\_world.py |
| Code | Python 3, Git, GitHub (branch `m3-localization`), Docker |

Repo: [github.com/AVT-Group-Project/Autonomous-Vehicle](https://github.com/AVT-Group-Project/Autonomous-Vehicle)

## 3. Sprint 1 goal

Have a fused position estimate (`/odometry/filtered`) and a first saved map, and know how far off our estimate is in metres.

## 4. Who is doing what

**Saiful** will add a GNSS sensor to the car so it publishes `/gps/fix`, and set up navsat\_transform to turn the GPS readings into map coordinates. Due 14 Dec.

**Hrishikesh** will configure the robot\_localization EKF, first with wheel odometry and IMU, then adding the GNSS input from Saiful. He will compare the output against the true position from Gazebo. Due 16 Dec.

**Athulkrishna** will run slam\_toolbox on the test track and the placeholder campus, tune the settings until walls look sharp and loops close, and save the maps as .pgm and .yaml. Once M1 gives us the route world, the same steps will be repeated on it. Due 16 Dec.

## 5. How we will check it

Our sprint is done when:

1. `/gps/fix` is publishing and the GPS track lines up with the road in RViz.
2. Over one lap of the test track, the EKF position stays within about 1 m of the Gazebo ground truth, and we have written down the actual error.
3. We have a saved map of the test track with no double walls, and a first map of the route where KE Block and the RBS Roundabout can be recognised (if the route world is ready in time).
4. Our config files and maps are merged into `main`.

For the review on 17 December we will show the saved map in RViz with the EKF path and the ground truth path drawn on top of it.
