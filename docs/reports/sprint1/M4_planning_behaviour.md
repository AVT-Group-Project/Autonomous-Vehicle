# M4 Planning & behaviour: Sprint 1 report

Date: 10 December 2026 (Sprint 1, 11 to 17 December)

From Aaron, sub-group master of M4 Planning & behaviour. Squad members: Aaron and Charles Bobby.

## What M4 does

We decide where the car should go and how it should behave on the way. For the selected route (KE Block, Lakeside, RBS Roundabout, Main Gate) that means three things: a road graph of the campus roads, a planner that finds a path on that graph, and a state machine that tells the car when to stop or give way.

## Roles

Sourav V P is the project master. He made the GitHub repository and finalised the tools after discussing with each sub-group master, and he is checking that everybody has the same toolchain. I am in charge of the M4 documentation, including this report, and of following up on our tasks.

## Tools

All squads use one toolchain: Ubuntu 22.04 (or WSL2), ROS 2 Humble, Gazebo Fortress with ros\_gz, RViz2 and rqt, robot\_localization and slam\_toolbox, OpenCV, Nav2, CadQuery and FreeCAD for the car, OpenStreetMap for the world, Python 3, Git and GitHub, and a Docker image for setup.

For M4 the important ones are OpenStreetMap (our road graph comes from the same export as the world), Python for the graph search, Nav2 for its path message and RViz to see the result. Our branch is `m4-planning` in [AVT-Group-Project/Autonomous-Vehicle](https://github.com/AVT-Group-Project/Autonomous-Vehicle).

## This week (11 to 17 Dec)

|  | Charles Bobby | Aaron |
| --- | --- | --- |
| Task | Build the road graph from the OpenStreetMap export: junctions as nodes, road pieces as edges with their lengths, saved as YAML | Write the route planner node (A\* or Dijkstra) that publishes `/plan`; draft the stop/yield state machine |
| Output | Graph file and a plot of the graph on top of the route | Path in RViz between two points; state machine diagram |
| Due | 14 Dec | 16 Dec |

Aaron's planner needs Charles's graph, so Charles will share a rough version by 13 Dec and Aaron can start on a hand-made test graph before that.

The state machine will have these states for now: drive, approach junction, stop, yield to pedestrian, emergency stop. We will go through it with Alister (M2) and Akshay Christopher (M5) before finalising, because they produce and use the signals it depends on.

## Done means

- The graph has nodes at KE Block, the Lakeside stretch, the RBS Roundabout entries and exits, and the Main Gate, and every edge length is roughly correct when checked against the map.
- Asking for KE Block to Main Gate gives a path that goes through the roundabout in the right direction.
- Removing one edge makes the planner find another way, or report that there is none.
- The state machine diagram is agreed by M2 and M5 and saved in `docs/`.

At the review we will pick a start and goal live in RViz and show the planned path.
