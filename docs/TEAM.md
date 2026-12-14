# Team

Autonomous Vehicle Technology elective, RSET (Rajagiri School of Engineering & Technology, Kakkanad).
Faculty in charge: **Anoop Thomas** (ECB08A).

Our job for the faculty is to build a map of a campus route and get a simulated
car to drive it on ROS 2. Everything is done in simulation, there is no real car.
The route is **KE Block → Lakeside → RBS Roundabout → Main Gate**.

## Project master / scrum master

**Sourav V P** (GitHub: [@CoderS-25](https://github.com/CoderS-25)).
He made this repository and the AVT-Group-Project organisation, finalised the
toolchain with the sub-group masters, and runs the standups and the sprint board.

## Squads

The faculty split the work into five squads (M1 to M5). Each squad has a
sub-group master who writes the squad's report and keeps its docs up to date.

| Squad | What it does | Sub-group master | Members | Branch |
|-------|--------------|------------------|---------|--------|
| M1 | Digital twin & integration | Sourav V P | Sourav V P, Alex Thomas | `m1-integration` |
| M2 | Perception | Alister | Alister, Amal, Abhishek | `m2-perception` |
| M3 | Localization & mapping | Saiful | Saiful, Hrishikesh, Athulkrishna | `m3-localization` |
| M4 | Planning & behaviour | Aaron | Aaron, Charles Bobby | `m4-planning` |
| M5 | Control & vehicle model | Akshay Christopher | Akshay Christopher, Akshay MM | `m5-control` |

## Members

GitHub usernames will be filled in as people make their accounts and get added
to the organisation. If yours is missing, add it in a PR (or tell Sourav).

| Name | Squad | Role | GitHub |
|------|-------|------|--------|
| Sourav V P | M1 | Project master, M1 sub-group master | [@CoderS-25](https://github.com/CoderS-25) |
| Alex Thomas | M1 | Repo setup, setup guide, interface doc | |
| Alister | M2 | M2 sub-group master, camera on the car | |
| Amal | M2 | Obstacle detection from LiDAR | |
| Abhishek | M2 | Lane detection from camera | |
| Saiful | M3 | M3 sub-group master, GNSS + navsat_transform | |
| Hrishikesh | M3 | EKF (robot_localization) | |
| Athulkrishna | M3 | SLAM maps (slam_toolbox) | |
| Aaron | M4 | M4 sub-group master, route planner + state machine | |
| Charles Bobby | M4 | Road graph from OpenStreetMap | |
| Akshay Christopher | M5 | M5 sub-group master, pure pursuit + safe stop | |
| Akshay MM | M5 | Vehicle parameters, bicycle model, speed PID | |

Sprint 1 tasks for each person are in the squad reports in
[`docs/reports/sprint1/`](reports/sprint1/).
