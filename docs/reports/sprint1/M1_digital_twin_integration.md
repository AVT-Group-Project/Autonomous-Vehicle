# M1 Digital twin & integration: Sprint 1 report

Date: 10 December 2026 (Sprint 1, 11 to 17 December)

Submitted by Sourav V P, sub-group master of M1 and scrum master of the project.

## About our squad

M1 is the digital twin and integration squad. There are two of us, Sourav V P and Alex Thomas. We look after the Gazebo model of the campus, the shared ROS 2 workspace, the topic names that the other squads use to talk to each other, and testing before anything is merged.

The route we have selected starts at KE Block, goes past Lakeside, through the RBS Roundabout and ends at the Main Gate. The whole team will build the simulation around this route.

## Who is responsible for what

As project master, I am responsible for creating the GitHub repository and finalising the tools. I did this after discussing with the sub-group masters of M2 to M5. I also have to make sure all 12 of us have the same toolchain installed and working. Each sub-group master writes their own squad's report and keeps their squad's documents up to date.

| Squad | Sub-group master |
| --- | --- |
| M1 Digital twin & integration | Sourav V P |
| M2 Perception | Alister |
| M3 Localization & mapping | Saiful |
| M4 Planning & behaviour | Aaron |
| M5 Control & vehicle model | Akshay Christopher |

## Tools we finalised

| Area | Tool | Why |
| --- | --- | --- |
| OS | Ubuntu 22.04 (or WSL2 on Windows 11) | Supported by ROS 2 Humble, works on most of our laptops |
| Middleware | ROS 2 Humble | Long term support release |
| Simulator | Gazebo Fortress with ros\_gz | Runs the campus world and the car's sensors |
| Visualisation | RViz2, rqt, rosbag2 | Seeing and recording sensor data |
| Car design | CadQuery, FreeCAD, URDF/xacro | Our car model was built with these |
| Campus model | OpenStreetMap and our osm\_to\_world.py script | Turns the map of the route into a Gazebo world |
| Perception | OpenCV, cv\_bridge | Camera processing |
| Localization and mapping | robot\_localization, slam\_toolbox | Sensor fusion and LiDAR maps |
| Planning and control | Nav2 and our own Python nodes | Paths and driving the car |
| Languages | Python 3, C++ where needed |  |
| Code and tasks | Git, GitHub, GitHub Projects |  |
| Setup | Docker image | For laptops that can't install ROS 2 directly |

The repository is [github.com/AVT-Group-Project/Autonomous-Vehicle](https://github.com/AVT-Group-Project/Autonomous-Vehicle), under the AVT-Group-Project organisation. Each squad works on its own branch (`m1-integration` to `m5-control`) and nothing goes into `main` without a pull request.

## Plan for this week (11 to 17 December)

By the end of the week we want the KE Block to Main Gate route running in Gazebo, and everyone in the team able to build and run the workspace on their own laptop.

1. Export the area around the route from OpenStreetMap.
2. Generate the Gazebo world and the route waypoints. Add what OpenStreetMap is missing, like the buildings near KE Block, the Lakeside edge, the roundabout island and the main gate.
3. Push the workspace to `main`, create the squad branches, turn on branch protection and set up the Sprint 1 board.
4. Write the interface document (topic names and message types) and help the others with setup.

## Individual work

| Name | Task | What we will show | By |
| --- | --- | --- | --- |
| Sourav V P | Generate the route world from OpenStreetMap and fix the missing buildings; run standups and the sprint board | Car spawning at KE Block in Gazebo | 15 Dec |
| Alex Thomas | Push the workspace, set up branches and the PR template, write the setup guide and interface document, help members with setup | Build check list showing every member's laptop | 13 Dec |

## When M1 counts as done

- The car can be spawned at KE Block and driven with the keyboard to the Main Gate without missing roads or falling through the ground.
- All 12 members have sent a screenshot of a clean `colcon build` and the world opening.
- `main` is protected, all five squad branches exist, and every member has at least one issue on the board.
- The interface document is merged in `docs/` and the other four sub-group masters have agreed to it.

At the review on 17 December we will drive the route live in Gazebo, and Alex will go through the build check list.
