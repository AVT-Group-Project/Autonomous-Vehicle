# Autonomous Vehicle (AVT elective, RSET)

Group project for our Autonomous Vehicle Technology elective. We are building a
simulated self-driving car on ROS 2 that maps and then drives a route on our
campus: **KE Block → Lakeside → RBS Roundabout → Main Gate**. Everything runs in
Gazebo, there is no real hardware.

Faculty in charge: Anoop Thomas. Project master: Sourav V P.

## Team

12 of us, in the five squads the faculty set up. Full list with names and tasks: [docs/TEAM.md](docs/TEAM.md).

| Squad | Sub-group master | Members |
|-------|------------------|---------|
| M1 Digital twin & integration | Sourav V P | Sourav V P, Alex Thomas |
| M2 Perception | Alister | Alister, Amal, Abhishek |
| M3 Localization & mapping | Saiful | Saiful, Hrishikesh, Athulkrishna |
| M4 Planning & behaviour | Aaron | Aaron, Charles Bobby |
| M5 Control & vehicle model | Akshay Christopher | Akshay Christopher, Akshay MM |

## Documents

| Doc | What's in it |
|-----|--------------|
| [docs/TEAM.md](docs/TEAM.md) | Members, roles, GitHub usernames |
| [docs/SUBTEAMS.md](docs/SUBTEAMS.md) | Which squad owns which folder, hand-offs, topics |
| [docs/HOW_IT_WORKS.md](docs/HOW_IT_WORKS.md) | ROS 2, Gazebo, SLAM and Nav2 explained for the team |
| [docs/reports/sprint1/](docs/reports/sprint1/) | Sprint 1 report from each squad (11 to 17 Dec) |
| [CONTRIBUTING.md](CONTRIBUTING.md) | Branches, pull requests and our rules |

## Repo layout

```
src/avt_description   car CAD, meshes, URDF (LiDAR, IMU)          M5
src/avt_gazebo        Gazebo worlds + ROS-Gazebo bridge            M1
src/avt_mapping       slam_toolbox config, saved maps              M3
src/avt_navigation    route waypoints, route driver, Nav2 config   M4
tools/                OSM -> Gazebo world, test track generator    M1
tests/                smoke test, route recording, render scripts  M1
docs/                 team docs, reports, pictures
```

# Simulated campus route map (how to run it)

Everything here runs in simulation. The pipeline is:

```
OpenStreetMap export ──tools/osm_to_world.py──▶ Gazebo world + route waypoints
        │
        ▼
Gazebo: CAD-designed F1-style car (Ackermann steering, LiDAR, IMU) drives the route
        │  /scan /odom /tf
        ▼
slam_toolbox builds the 2D occupancy map ──map_saver──▶ maps/campus_route.pgm + .yaml
        │
        ▼
Nav2 loads the saved map and drives the route autonomously
```

> **Route world still in progress.** The route is fixed (KE Block → Lakeside →
> RBS Roundabout → Main Gate), but `campus_route.sdf` is still the placeholder
> campus made by `tools/make_placeholder_osm.py`. M1 is exporting the real area
> from OpenStreetMap this sprint; swapping it in is one command (step 2 below)
> and nothing else changes.

## 0. Set up (once per laptop)

> **Humble / Fortress note.** The team toolchain is Ubuntu 22.04 + ROS 2 Humble +
> Gazebo Fortress, but the files in this repo were first written for Jazzy +
> Harmonic. On Humble/Fortress use `ros-humble-*` packages and rename the Gazebo
> plugins: `gz-sim-*-system` → `ignition-gazebo-*-system`,
> `gz::sim::systems::` → `ignition::gazebo::systems::`, `<gz_frame_id>` →
> `<ignition_frame_id>`, and run `ign gazebo` instead of `gz sim`.
> (M1 will move `main` over to Humble/Fortress names so this step goes away.)


Ubuntu 24.04 (native, or WSL2 on Windows 11) with **ROS 2 Jazzy**:
follow https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html, then

```bash
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-slam-toolbox \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-nav2-simple-commander \
  ros-jazzy-teleop-twist-keyboard python3-colcon-common-extensions
```

Or use the `Dockerfile` in this folder (same packages): `docker build -t avt-ros:jazzy .`

## 1. Build

```bash
cd ~/avt_ws            # this folder
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Changing the car's design

```bash
pip install cadquery
python3 src/avt_description/cad/avt_car_cad.py   # rewrites meshes/*.stl and cad/step/*.step
colcon build --symlink-install
bash tests/render_views.sh                         # optional: new pictures in docs/views/
```
To look at it in FreeCAD: File → Open → `src/avt_description/cad/step/car_assembly.step`.
Keep the wheelbase/track/wheel radius in `avt_car.urdf.xacro` the same as in the CAD file.

## 2. (When we know the campus) generate the real world

1. On https://www.openstreetmap.org zoom to the campus, click **Export**, pick the
   area around the route, and save `map.osm` into `tools/data/campus.osm`.
   Check the campus buildings and roads are drawn in OSM; if some are missing,
   M1 can add them in the OSM file (or on OSM itself).
2. Note the latitude/longitude of the route start and end (right-click in
   OSM → "Show address" or Google Maps → click the point).
3. Run:
   ```bash
   python3 tools/osm_to_world.py tools/data/campus.osm \
     --start "LAT,LON" --end "LAT,LON" \
     --world src/avt_gazebo/worlds/campus_route.sdf \
     --route src/avt_navigation/config/route_waypoints.yaml
   colcon build --symlink-install
   ```

## Test track (harder world)

Besides the campus route there is a 774 m **test track** (`tools/make_test_track.py`):
90° corners, a chicane lined with cones, two hairpins, a 3 m hill (8 % grade)
and a 1.5 m hill (5 %) with concrete barriers, parked cars, vans, trucks, a bus
at a bus stop, a parking lot, lamp posts, buildings, trees, and two vehicles
driving round service roads. Pictures: `docs/track_views/`, plan with heights:
`docs/test_track_plan.png`.

```bash
ros2 launch avt_mapping map_route.launch.py track:=test_track gui:=false
# save the map as campus_route but with another name, e.g.
ros2 run nav2_map_server map_saver_cli -f src/avt_mapping/maps/test_track --ros-args -p use_sim_time:=true
```
Change the track (turns, hills, objects) by editing `LAYOUT`, `HILLS` and the
placement code in the script, then re-run it (`--no-traffic` leaves out the
moving vehicles):
```bash
python3 tools/make_test_track.py --world src/avt_gazebo/worlds/test_track.sdf \
  --route src/avt_navigation/config/test_track_route.yaml --plot docs/test_track_plan.png
```

## 3. Build the map (the faculty deliverable)

```bash
ros2 launch avt_mapping map_route.launch.py
```

Gazebo and RViz open, the car drives the route by itself, and the map grows
in RViz. When the terminal says **"Route finished"**, in a second terminal:

```bash
source ~/avt_ws/install/setup.bash
ros2 run nav2_map_server map_saver_cli -f src/avt_mapping/maps/campus_route \
  --ros-args -p use_sim_time:=true
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '$PWD/src/avt_mapping/maps/campus_route_posegraph'}"
```

Tip: closing the Gazebo window stops the whole run. To keep it safe, start with
`gui:=false` and open the window separately with `gz sim -g` (Humble/Fortress:
`ign gazebo -g`); closing that window then stops nothing.

`campus_route.pgm` is the map image, `campus_route.yaml` its scale and origin.

Prefer driving yourself? Start `ros2 launch avt_gazebo sim.launch.py rviz:=true`,
`ros2 launch avt_mapping slam.launch.py`, and
`ros2 run teleop_twist_keyboard teleop_twist_keyboard`.

**From a recording instead of live:** `recordings/campus_route_drive` is a rosbag
of one full drive. Run `ros2 launch avt_mapping slam.launch.py`, then
`ros2 bag play recordings/campus_route_drive --clock`, then save as above.

## 4. Drive the route on the saved map with Nav2

```bash
colcon build --symlink-install   # so the saved map is installed
ros2 launch avt_navigation navigate_route.launch.py
```

## Tests

`tests/smoke_test.sh` (sensors + 60 s of driving, headless) and
`tests/record_route_drive.sh` (full route, rosbag, odometry preview map).

See `docs/HOW_IT_WORKS.md` for the concepts, `docs/TEAM.md` for the team and `docs/SUBTEAMS.md` for who owns what.

`docs/views/` has pictures of the car; `docs/odom_preview_placeholder.png` is a quick preview of the placeholder route
painted from odometry by the test script (not the SLAM map).
