# How it works (for the whole team)

**ROS 2** is the middleware: separate programs ("nodes") exchange messages on
named "topics" (`/scan`, `/odom`, `/cmd_vel`). **TF** keeps track of where every
coordinate frame is: `map → odom → base_footprint → base_link → lidar_link`.

**Gazebo Harmonic** is the physics simulator. Our world file is generated from
OpenStreetMap: each building outline is extruded to its height, so the
simulated LiDAR sees walls where the real campus has them. `ros_gz_bridge`
copies Gazebo's sensor data onto ROS 2 topics (`config/gz_bridge.yaml`).

**The vehicle** is an F1-style open-wheel race car (original design and livery:
navy, orange and carbon black), 4.8 m long and 2.0 m wide over the front wing,
designed in CAD: `src/avt_description/cad/avt_car_cad.py` is a parametric
CadQuery (OpenCascade) model with a monocoque and nose, sidepods, airbox, halo,
front and rear wings, floor and diffuser, suspension arms, driver helmet and
slick tyres. Running it writes:
- `meshes/*.stl` in metres, used by Gazebo and RViz (one mesh per part, so each
  gets its own colour)
- `cad/step/*.step` in millimetres for CAD tools; `cad/step/car_assembly.step`
  is the whole coloured car with wheels in place (open it in FreeCAD)

Pictures from several angles are in `docs/views/` (re-make them with
`tests/render_views.sh`). The URDF (`avt_car.urdf.xacro`) puts those meshes on a
real car layout:
- 4 wheels, 3.0 m wheelbase, 1.55 m track, 0.36 m wheel radius
- Ackermann steering: rear-wheel drive, front wheels steer up to 0.7 rad, so
  the minimum turning radius is about 3.6 m and it **cannot turn on the spot**
- a 360° 2D LiDAR on top of the airbox, 720 beams, 40 m range, 10 Hz, 1.1 m up (`/scan`)
- an IMU at 50 Hz (`/imu`)
- odometry (`/odom` and TF `odom → base_footprint`; base_footprint is on the
  ground under the rear axle centre, the usual reference point for a car)

Collision uses simple boxes and cylinders, not the meshes, so physics stays fast.

**Mapping = SLAM** (Simultaneous Localisation And Mapping). Odometry alone drifts
slowly; slam_toolbox matches each new laser scan against the map built so far
to correct the pose, and closes loops when it revisits a place. It publishes
`/map` (an occupancy grid: white = free, black = wall, grey = unknown) and the
TF `map → odom`. We use 10 cm cells.

**Saving**: `map_saver_cli` writes the grid as a `.pgm` image + `.yaml` (cell
size, origin). The serialized pose graph lets us extend the map later.

**Navigation**: Nav2 loads the saved map, localises with AMCL (particle filter
matching scans to the map), plans a car-drivable path with Smac Hybrid-A* (respects
the turning radius), and follows it with Regulated Pure Pursuit. `route_follower` sends the route waypoints as a list of goals.

**Why the route driver?** To build a map you must drive the route, but Nav2
needs a map to drive. `route_driver` breaks that loop: it follows the route
waypoints using odometry only (pure pursuit, with the turn rate limited to
what the steering allows), which is accurate enough in sim.

## Hills, moving traffic and a 2D map
The test track has uphill and downhill sections, but our map is 2D (a floor
plan). What that means in practice:
- **Slopes:** the LiDAR is a flat fan 1.1 m up that tilts with the car. At the
  foot of a hill it hits the road surface about 14 m ahead (1.1 m / 8 %), which
  SLAM briefly draws as a wall; once the car is on the slope the fan is
  parallel to the road again and later scans clear it. The hills use smooth
  cosine-shaped ramps and gentle grades to keep this small, and the barriers
  along them give SLAM good features. The car itself climbs and descends fine.
- **Moving traffic:** the two moving vehicles leave short "ghost" trails in the
  map that are cleared when the area is seen empty again. Real autonomous cars
  have the same problem; filtering moving objects is a good project task.
- **Nav2 on slopes:** AMCL and the costmaps work in 2D (x, y, heading), so they
  still work on hills as long as the phantom ground hits are filtered: raise
  `obstacle_min_range` / use the barriers, or move to a 3D LiDAR.
- Proper fixes: a 3D LiDAR plus `pointcloud_to_laserscan` with a height
  window, pitch-compensating the scan with the IMU, or a 3D SLAM package.

## Known simplifications (good tasks for later)
- Odometry is the simulator's exact pose. Add noise (or use wheel odometry) to
  make mapping more realistic.
- 2D map only. A 3D LiDAR + a 3D SLAM package would map kerbs and slopes.
- The campus world is flat: OSM has no terrain height (the test track has hills).
- No GPS. Gazebo has a NavSat sensor and `robot_localization` can fuse it, which
  would tie the map to real latitude/longitude.
