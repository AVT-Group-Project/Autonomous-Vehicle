# Who owns what

We follow the five squads the faculty gave us. People are listed in [TEAM.md](TEAM.md).

| Squad | Owns in this repo | Sprint 1 focus |
|-------|-------------------|----------------|
| M1 Digital twin & integration | `src/avt_gazebo`, `tools/`, `tests/`, `Dockerfile`, `README.md`, `docs/` | Campus route world from OpenStreetMap (KE Block to Main Gate), everyone building the workspace, branch setup, interface doc |
| M2 Perception | new `avt_perception` package, camera in `avt_description/urdf` | Front camera on `/camera/image_raw`, LiDAR obstacle clusters on `/obstacles`, OpenCV lane lines |
| M3 Localization & mapping | `src/avt_mapping`, new EKF / navsat config | GNSS on `/gps/fix`, robot_localization EKF on `/odometry/filtered`, slam_toolbox maps of the test track and route |
| M4 Planning & behaviour | new `avt_planning` package, `src/avt_navigation` (route + Nav2 config) | Road graph from OSM, A*/Dijkstra planner on `/plan`, stop/yield state machine |
| M5 Control & vehicle model | `src/avt_description` (car CAD + URDF), controller nodes | Vehicle parameter sheet, bicycle model, speed PID, pure pursuit, safe stop on `/cmd_vel` |

## Hand-offs between squads

- M1 → everyone: the world files and the route waypoints (`src/avt_navigation/config/route_waypoints.yaml`).
- M3 → M4, M5: the saved map (`src/avt_mapping/maps/`) and the pose on `/odometry/filtered`.
- M2 → M4, M5: `/obstacles` (and later traffic signals) for the state machine and the safe stop.
- M4 → M5: the path on `/plan`.
- M5 is the only squad that publishes `/cmd_vel`.
- Sensor topics stay named `/scan`, `/odom`, `/imu` so nobody's code breaks when the car changes.

M1 writes the full list of topics and message types in `docs/INTERFACES.md`, and all
sub-group masters agree on it before we start merging nodes.

## Branches and reviews

Each squad works on its own branch (see TEAM.md) and opens a pull request into `main`.
See [CONTRIBUTING.md](../CONTRIBUTING.md).
