# M2 Perception: Sprint 1 report

Date: 10 December 2026 (Sprint 1, 11 to 17 December)

Prepared by Alister (sub-group master, M2 Perception)

Our squad handles what the car "sees". In this first sprint we want the simulated car to have a working front camera, and we want our first lane and obstacle detections showing up in RViz. Most of the testing this week will be on the test track, and we will move to the KE Block to Main Gate route once M1 has the campus world ready.

## Team

- Alister (sub-group master)
- Amal
- Abhishek

Project master: Sourav V P. He created the GitHub repository and finalised the tools after talking with all the sub-group masters, and he is checking that every member has the same setup. Writing and maintaining the M2 report and documents is my responsibility as sub-group master.

## Toolchain

We are using the same toolchain as every other squad:

- Ubuntu 22.04 (some of us on WSL2)
- ROS 2 Humble, with RViz2, rqt and rosbag2
- Gazebo Fortress and the ros\_gz bridge
- OpenCV and cv\_bridge (these are the main ones for us)
- robot\_localization, slam\_toolbox and Nav2 (used by the other squads)
- CadQuery, FreeCAD and URDF/xacro for the car model
- OpenStreetMap for the campus world
- Python 3 for our nodes
- Git and GitHub, with a Docker image as a backup setup

Our code goes on the `m2-perception` branch of [AVT-Group-Project/Autonomous-Vehicle](https://github.com/AVT-Group-Project/Autonomous-Vehicle) and into `main` by pull request.

## What we are doing from 11 to 17 December

### Alister: camera on the car

Add a front camera to the car's URDF with the Gazebo camera plugin, and bridge it to ROS 2 as `/camera/image_raw`. After that, drive one lap of the test track and record a rosbag of the camera and LiDAR so Amal and Abhishek can test without running Gazebo every time. Target: 13 Dec.

### Amal: obstacles from the LiDAR

Write a node that reads `/scan`, groups nearby points into clusters, and publishes the position of each cluster on `/obstacles` as RViz markers. The test track already has traffic cars, so those will be the first test. Target: 16 Dec.

### Abhishek: lane lines from the camera

Write a first lane detection node with OpenCV: colour threshold, Canny edges, then Hough lines. Draw the detected lines back on the image so we can check them in rqt. Target: 16 Dec.

## Our checklist for done

- [ ] The camera image shows in RViz when the car is spawned.
- [ ] The rosbag of one full test track lap is uploaded for the squad.
- [ ] The obstacle node marks the traffic cars on the test track, and markers move when the cars move.
- [ ] The lane node draws lines that follow the track edges on most frames of the rosbag.
- [ ] All three nodes are merged through pull requests and the workspace still builds.

## Review on 17 December

We will play the rosbag and show the camera view with lane lines next to the LiDAR view with obstacle markers. If M1's route world is ready by then, we will also run the camera at the KE Block start point.
