#!/usr/bin/env python3
"""Generate the AVT TEST TRACK: a closed circuit for testing mapping and
navigation in harder conditions than the campus route.

    python3 tools/make_test_track.py \
        --world src/avt_gazebo/worlds/test_track.sdf \
        --route src/avt_navigation/config/test_track_route.yaml

What is on it (all original, simple shapes, no real-world brands):
  * ~650 m loop, 8 m wide asphalt road with lane markings
  * 90-degree corners, a left-right-left chicane, two hairpins
  * a big hill (8 % grade, 3 m high) and a smaller one (5 %, 1.5 m) with
    guard rails, i.e. uphill AND downhill sections
  * parked cars, vans, trucks, a bus at a bus stop, a parking lot,
    traffic cones, concrete barriers, lamp posts, buildings, trees
  * moving traffic (cars driving loops on service roads) unless --no-traffic

Slopes and a 2D LiDAR: the LiDAR is a flat fan 1.1 m above the road. Climbing
or cresting, the fan tilts with the car and can briefly hit the road surface
ahead (shown as a short phantom wall that later scans clear). Grades are kept
gentle (5-8 %) with long smooth transitions to limit this. See
docs/HOW_IT_WORKS.md for the options (3D LiDAR, pitch-compensated scans).

Coordinates: start/finish line at the origin, heading +x. The vehicle spawns
there, so Gazebo's world frame = odom = SLAM map frame.
"""
import argparse
import math
import random

import yaml

ROAD_W = 8.0

# ---------------------------------------------------------------- centre line
# ('S', length) straight;  ('A', radius, degrees) arc, + = left, - = right
LAYOUT = [
    ('S', 150.0),                 # start/finish straight + big hill
    ('A', 15.0, 90),              # left, heading north
    ('S', 25.0),
    ('A', 25.0, 30), ('A', 25.0, -60), ('A', 25.0, 30),   # chicane
    ('S', 20.0),
    ('A', 15.0, 90),              # left, heading west
    ('S', 25.0),
    ('A', 11.0, -180),            # hairpin right, heading east
    ('S', 25.0),
    ('A', 11.0, 180),             # hairpin left, heading west
    ('S', 140.0),                 # back straight + small hill
]
# Hills: (centre line segment index, start s, flat top length, height, max grade)
HILLS = [(0, 12.0, 10.0, 3.0, 0.08), (12, 15.0, 10.0, 1.5, 0.05)]


def ramp_len(height, grade):
    # A cosine ramp of length L rising H has max grade (pi/2) * H / L.
    return math.pi / 2 * height / grade


def hill_len(top, height, grade):
    return 2 * ramp_len(height, grade) + top


def build_centreline(step=0.5):
    """Returns list of (s, x, y, yaw, seg_index) every `step` m, closed back to the start."""
    pts, x, y, h, s = [], 0.0, 0.0, 0.0, 0.0
    segs = list(LAYOUT)

    def run(seg, idx):
        nonlocal x, y, h, s
        if seg[0] == 'S':
            n = max(1, int(round(seg[1] / step)))
            for _ in range(n):
                pts.append((s, x, y, h, idx))
                x += step * math.cos(h); y += step * math.sin(h); s += step
        else:
            r, deg = seg[1], seg[2]
            ang = math.radians(deg)
            n = max(2, int(round(abs(ang) * r / step)))
            dth = ang / n
            ds = abs(ang) * r / n
            for _ in range(n):
                pts.append((s, x, y, h, idx))
                x += ds * math.cos(h + dth / 2); y += ds * math.sin(h + dth / 2)
                h += dth; s += ds

    for i, seg in enumerate(segs):
        run(seg, i)
    # Close the loop: heading is now west. Straight, left 90 (south),
    # straight, left 90 (east), straight back to the origin.
    R = 15.0
    xe = -12.0
    lw = x - xe - R + R  # straight west so that after the two arcs we end at x = xe
    lw = x - xe
    ls = y - 2 * R
    assert lw > 0 and ls > 0, (lw, ls)
    closing = [('S', lw - R), ('A', R, 90), ('S', ls), ('A', R, 90), ('S', -xe - R + R)]
    # account for arc displacement: first arc moves x by -R, second by +R
    closing[0] = ('S', lw)
    for j, seg in enumerate(closing):
        run(seg, len(segs) + j)
    pts.append((s, x, y, h, len(segs) + len(closing) - 1))
    return pts, (x, y)


def hill_profile(seg_s, top, height, grade):
    """Smooth hill: cosine ramp up, flat top, cosine ramp down. Returns z(seg_s)."""
    ramp = ramp_len(height, grade)
    if seg_s < 0 or seg_s > 2 * ramp + top:
        return 0.0
    if seg_s < ramp:
        return height * 0.5 * (1 - math.cos(math.pi * seg_s / ramp))
    if seg_s < ramp + top:
        return height
    d = seg_s - ramp - top
    return height * 0.5 * (1 + math.cos(math.pi * min(d, ramp) / ramp))


def add_elevation(pts):
    seg_start = {}
    for s, _, _, _, i in pts:
        seg_start.setdefault(i, s)
    out = []
    for s, x, y, h, i in pts:
        z = 0.0
        for si, s0, L, H, g in HILLS:
            if i == si:
                z = max(z, hill_profile(s - seg_start[i] - s0, L, H, g))
        out.append((s, x, y, h, z))
    return out


# Service roads with moving traffic: ((x0, y0), (x1, y1), speed m/s, vehicle kind)
TRAFFIC_LOOPS = [((27, 15), (85, 50), 5.0, 'car'), ((-72, -25), (-48, 150), 4.0, 'van')]


# ---------------------------------------------------------------- SDF helpers
def mat(r, g, b):
    return f'<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material>'


def box_vis(name, pose, size, color, collide=True):
    g = f'<geometry><box><size>{size[0]:.3f} {size[1]:.3f} {size[2]:.3f}</size></box></geometry>'
    p = ' '.join(f'{v:.4f}' for v in pose)
    c = f'<collision name="{name}_c"><pose>{p}</pose>{g}</collision>' if collide else ''
    return f'{c}<visual name="{name}"><pose>{p}</pose>{g}{mat(*color)}</visual>'


def cyl_vis(name, pose, r, L, color, collide=True):
    g = f'<geometry><cylinder><radius>{r}</radius><length>{L}</length></cylinder></geometry>'
    p = ' '.join(f'{v:.4f}' for v in pose)
    c = f'<collision name="{name}_c"><pose>{p}</pose>{g}</collision>' if collide else ''
    return f'{c}<visual name="{name}"><pose>{p}</pose>{g}{mat(*color)}</visual>'


def static_model(name, pose, body):
    p = ' '.join(f'{v:.4f}' for v in pose)
    return f'<model name="{name}"><static>true</static><pose>{p}</pose><link name="link">{body}</link></model>\n'


CAR_COLOURS = [(0.75, 0.1, 0.1), (0.1, 0.3, 0.7), (0.85, 0.85, 0.85), (0.15, 0.15, 0.15), (0.2, 0.55, 0.3),
               (0.9, 0.7, 0.1), (0.5, 0.5, 0.55), (0.45, 0.2, 0.55)]


def vehicle_body(kind, color):
    """Simple vehicle shapes, origin on the ground at the centre, facing +x."""
    tyre = (0.08, 0.08, 0.08)
    glass = (0.2, 0.28, 0.38)
    b = ''
    if kind == 'car':
        L, W, wr = 4.3, 1.8, 0.32
        b += box_vis('body', (0, 0, 0.65, 0, 0, 0), (L, W, 0.65), color)
        b += box_vis('cabin', (-0.2, 0, 1.22, 0, 0, 0), (2.2, W - 0.1, 0.5), glass)
        b += box_vis('roof', (-0.2, 0, 1.49, 0, 0, 0), (2.0, W - 0.15, 0.05), color, False)
        axles = (1.35, -1.35)
    elif kind == 'van':
        L, W, wr = 5.0, 2.0, 0.35
        b += box_vis('body', (0, 0, 1.25, 0, 0, 0), (L, W, 1.9), color)
        b += box_vis('screen', (2.3, 0, 1.6, 0, 0, 0), (0.42, W - 0.2, 0.7), glass, False)
        axles = (1.7, -1.7)
    elif kind == 'truck':
        L, W, wr = 8.5, 2.5, 0.5
        b += box_vis('cab', (3.2, 0, 1.7, 0, 0, 0), (2.0, W, 2.6), color)
        b += box_vis('screen', (4.21, 0, 2.3, 0, 0, 0), (0.02, W - 0.3, 0.9), glass, False)
        b += box_vis('cargo', (-1.0, 0, 2.2, 0, 0, 0), (6.2, W, 3.2), (0.9, 0.9, 0.88))
        axles = (3.2, -2.0, -3.3)
    else:  # bus
        L, W, wr = 12.0, 2.55, 0.5
        b += box_vis('body', (0, 0, 1.75, 0, 0, 0), (L, W, 3.0), color)
        b += box_vis('windows', (0, 0, 2.3, 0, 0, 0), (L - 0.6, W + 0.02, 1.0), glass, False)
        axles = (4.2, -3.8)
    for i, ax in enumerate(axles):
        for side in (1, -1):
            b += cyl_vis(f'w{i}{"l" if side > 0 else "r"}', (ax, side * (W / 2 - 0.1), wr, math.pi / 2, 0, 0),
                         wr, 0.3, tyre)
    return b


# ---------------------------------------------------------------- world
def frame(pts, s):
    """Interpolated (x, y, yaw, z) at arc length s along the closed centre line."""
    total = pts[-1][0]
    s %= total
    lo, hi = 0, len(pts) - 1
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if pts[mid][0] <= s:
            lo = mid
        else:
            hi = mid
    a, b = pts[lo], pts[hi]
    t = 0.0 if b[0] == a[0] else (s - a[0]) / (b[0] - a[0])
    yaw = a[3] + t * math.atan2(math.sin(b[3] - a[3]), math.cos(b[3] - a[3]))
    return (a[1] + t * (b[1] - a[1]), a[2] + t * (b[2] - a[2]), yaw, a[4] + t * (b[4] - a[4]))


def offset(pts, s, lat):
    x, y, yaw, z = frame(pts, s)
    return x - lat * math.sin(yaw), y + lat * math.cos(yaw), yaw, z


def pitch_at(pts, s):
    z0 = frame(pts, s - 0.5)[3]
    z1 = frame(pts, s + 0.5)[3]
    return -math.atan2(z1 - z0, 1.0)  # SDF pitch: positive = nose down


def build_world(pts, traffic, seed):
    rnd = random.Random(seed)
    total = pts[-1][0]
    W = []
    W.append('''<?xml version="1.0"?>
<!-- Generated by tools/make_test_track.py. Do not edit by hand: re-run the script. -->
<sdf version="1.9">
  <world name="test_track">
    <physics name="4ms" type="ignored"><max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <scene><ambient>0.6 0.6 0.6 1</ambient><background>0.7 0.8 0.95 1</background><grid>false</grid></scene>
    <light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>0 0 80 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>-0.4 0.3 -0.85</direction></light>
    <model name="ground"><static>true</static><link name="link">
      <collision name="c"><geometry><plane><normal>0 0 1</normal><size>3000 3000</size></plane></geometry></collision>
      <visual name="v"><geometry><plane><normal>0 0 1</normal><size>3000 3000</size></plane></geometry>
        <material><ambient>0.33 0.52 0.28 1</ambient><diffuse>0.33 0.52 0.28 1</diffuse></material></visual>
    </link></model>
''')
    asphalt = (0.22, 0.22, 0.24)
    white = (0.95, 0.95, 0.95)
    # Road: 1 m slabs along the centre line. On flat ground they are thin
    # visuals only; on hills they are 0.6 m thick solid ramps the car drives on.
    road, ramps = [], []
    s = 0.0
    seg = 1.0
    i = 0
    while s < total:
        x, y, yaw, z = frame(pts, s + seg / 2)
        if z > 0.005:
            p = pitch_at(pts, s + seg / 2)
            th = 0.6
            # Place the slab so its top surface passes through the road height.
            zc = z - th / 2 * math.cos(p)
            ramps.append(box_vis(f'r{i}', (x, y, zc, 0, p, yaw), (seg + 0.08, ROAD_W, th), asphalt))
            if int(s) % 6 < 3:
                ramps.append(box_vis(f'm{i}', (x, y, z + 0.005, 0, p, yaw), (seg + 0.02, 0.15, 0.01), white, False))
        else:
            road.append(box_vis(f'r{i}', (x, y, 0.01, 0, 0, yaw), (seg + 0.08, ROAD_W, 0.02), asphalt, False))
            if int(s) % 6 < 3:
                road.append(box_vis(f'm{i}', (x, y, 0.025, 0, 0, yaw), (seg + 0.02, 0.15, 0.01), white, False))
            for lat in (ROAD_W / 2 - 0.25, -ROAD_W / 2 + 0.25):
                ex, ey, _, _ = offset(pts, s + seg / 2, lat)
                road.append(box_vis(f'e{i}{"l" if lat > 0 else "r"}', (ex, ey, 0.025, 0, 0, yaw),
                                    (seg + 0.02, 0.12, 0.01), white, False))
        s += seg
        i += 1
    W.append(static_model('road', (0, 0, 0, 0, 0, 0), ''.join(road)))
    W.append(static_model('hills', (0, 0, 0, 0, 0, 0), ''.join(ramps)))

    # Start/finish line (chequered strip).
    sf = ''.join(box_vis(f'sf{k}', (0, -ROAD_W / 2 + 0.5 * k + 0.25, 0.03, 0, 0, 0), (0.5, 0.5, 0.01),
                         white if k % 2 == 0 else (0.05, 0.05, 0.05), False) for k in range(int(ROAD_W / 0.5)))
    W.append(static_model('start_line', (2.0, 0, 0, 0, 0, 0), sf))

    n = [0]

    def place(name, s, lat, body, yaw_off=0.0, z_off=0.0, follow_pitch=False):
        x, y, yaw, z = offset(pts, s, lat)
        p = pitch_at(pts, s) if follow_pitch else 0.0
        n[0] += 1
        W.append(static_model(f'{name}_{n[0]}', (x, y, z + z_off, 0, p, yaw + yaw_off), body))

    seg_start = {}
    for s_, _, _, _, _ in pts:
        pass
    # Segment start positions (arc length) for placing things per section.
    starts, s_acc = [], 0.0
    for seg_def in LAYOUT:
        starts.append(s_acc)
        s_acc += seg_def[1] if seg_def[0] == 'S' else abs(math.radians(seg_def[2])) * seg_def[1]

    # Guard rails along both hills (concrete barriers, 2 m blocks, following the slope).
    barrier = box_vis('b', (0, 0, 0.45, 0, 0, 0), (2.0, 0.5, 0.9), (0.75, 0.75, 0.72))
    for si, s0, L, H, g in HILLS:
        s = starts[si] + s0 - 4
        while s < starts[si] + s0 + hill_len(L, H, g) + 4:
            for lat in (ROAD_W / 2 + 0.4, -ROAD_W / 2 - 0.4):
                place('barrier', s, lat, barrier, follow_pitch=True)
            s += 2.1

    # Parked cars along the start straight (before the hill), both sides.
    for k in range(4):
        place('parked_car', 3 + k * 5.2, ROAD_W / 2 + 1.6, vehicle_body('car', rnd.choice(CAR_COLOURS)))
        place('parked_car', 6 + k * 5.4, -ROAD_W / 2 - 1.6, vehicle_body('car', rnd.choice(CAR_COLOURS)), math.pi)
    # Traffic cones through the chicane (on both edges).
    cone = (cyl_vis('base', (0, 0, 0.02, 0, 0, 0), 0.25, 0.04, (0.1, 0.1, 0.1)) +
            cyl_vis('c1', (0, 0, 0.2, 0, 0, 0), 0.17, 0.32, (1.0, 0.4, 0.0)) +
            cyl_vis('c2', (0, 0, 0.5, 0, 0, 0), 0.09, 0.3, (0.95, 0.95, 0.95)))
    s = starts[3]
    while s < starts[6]:
        for lat in (ROAD_W / 2 + 0.3, -ROAD_W / 2 - 0.3):
            place('cone', s, lat, cone)
        s += 3.0
    # Bus stop + bus on the hairpin-to-hairpin straight.
    shelter = (box_vis('roof', (0, 0, 2.5, 0, 0, 0), (4.0, 1.6, 0.1), (0.3, 0.3, 0.35)) +
               box_vis('back', (0, -0.75, 1.25, 0, 0, 0), (4.0, 0.08, 2.5), (0.5, 0.6, 0.7)) +
               cyl_vis('p1', (1.9, 0.7, 1.25, 0, 0, 0), 0.05, 2.5, (0.3, 0.3, 0.35)) +
               cyl_vis('p2', (-1.9, 0.7, 1.25, 0, 0, 0), 0.05, 2.5, (0.3, 0.3, 0.35)))
    place('bus_stop', starts[10] + 12, -ROAD_W / 2 - 3.5, shelter)
    place('bus', starts[10] + 12, -ROAD_W / 2 - 1.6, vehicle_body('bus', (0.85, 0.75, 0.1)))
    # Trucks and vans parked along the back straight (after the small hill).
    for k, kind in enumerate(['truck', 'van', 'truck', 'van', 'car', 'van']):
        place(kind, starts[12] + 3 + k * 10, ROAD_W / 2 + 2.0, vehicle_body(kind, rnd.choice(CAR_COLOURS)))
    # Lamp posts every 25 m on the outside of the whole loop.
    lamp = (cyl_vis('pole', (0, 0, 3.0, 0, 0, 0), 0.08, 6.0, (0.4, 0.4, 0.42)) +
            box_vis('head', (0, 0.6, 6.0, 0, 0, 0), (0.3, 1.2, 0.15), (0.4, 0.4, 0.42), False))
    s = 10.0
    while s < total - 5:
        x, y, yaw, z = offset(pts, s, -ROAD_W / 2 - 1.0)
        if z < 0.01:
            place('lamp', s, -ROAD_W / 2 - 1.0, lamp)
        s += 25.0

    # Parking lot inside the loop, next to the start straight.
    lot = box_vis('lot', (0, 0, 0.012, 0, 0, 0), (40, 22, 0.02), (0.3, 0.3, 0.32), False)
    for k in range(9):
        lot += box_vis(f'line{k}', (-18 + k * 4.5, 5.5, 0.025, 0, 0, 0), (0.12, 5.0, 0.01), white, False)
        lot += box_vis(f'lineb{k}', (-18 + k * 4.5, -5.5, 0.025, 0, 0, 0), (0.12, 5.0, 0.01), white, False)
    W.append(static_model('parking_lot', (55, 32, 0, 0, 0, 0), lot))
    for k in range(8):
        if rnd.random() < 0.8:
            kind = 'van' if rnd.random() < 0.25 else 'car'
            W.append(static_model(f'lot_car_{k}', (55 - 15.75 + k * 4.5, 32 + 5.5, 0, 0, 0, math.pi / 2),
                                  vehicle_body(kind, rnd.choice(CAR_COLOURS))))
        if rnd.random() < 0.6:
            W.append(static_model(f'lot_carb_{k}', (55 - 15.75 + k * 4.5, 32 - 5.5, 0, 0, 0, -math.pi / 2),
                                  vehicle_body('car', rnd.choice(CAR_COLOURS))))

    # Service roads (drawn always; the traffic on them only with traffic on).
    def on_service_road(x, y, m):
        for (x0, y0), (x1, y1), _, _ in TRAFFIC_LOOPS:
            if (x0 - m <= x <= x1 + m and y0 - m <= y <= y1 + m and
                    not (x0 + m < x < x1 - m and y0 + m < y < y1 - m)):
                return True
        return False

    for k, ((x0, y0), (x1, y1), _, _) in enumerate(TRAFFIC_LOOPS):
        sr = ''
        for j, (cx, cy, lx, ly) in enumerate([((x0 + x1) / 2, y0, x1 - x0 + 5, 5), ((x0 + x1) / 2, y1, x1 - x0 + 5, 5),
                                              (x0, (y0 + y1) / 2, 5, y1 - y0 + 5), (x1, (y0 + y1) / 2, 5, y1 - y0 + 5)]):
            sr += box_vis(f's{j}', (cx, cy, 0.008, 0, 0, 0), (lx, ly, 0.016), (0.28, 0.28, 0.3), False)
        W.append(static_model(f'service_road_{k}', (0, 0, 0, 0, 0, 0), sr))

    # Buildings outside the loop and trees scattered around (kept off the road).
    def clear(x, y, margin):
        return all(math.hypot(x - px, y - py) > ROAD_W / 2 + margin for _, px, py, _, _ in pts[::4])

    blds = [(40, -30, 30, 14, 9), (95, -32, 24, 16, 14), (150, -10, 14, 30, 7), (160, 60, 16, 26, 11),
            (60, 120, 40, 14, 8), (-30, 110, 22, 22, 18), (-45, 40, 14, 40, 6), (10, 70, 20, 12, 5),
            (115, 30, 18, 14, 4), (-10, -35, 26, 14, 12), (205, 40, 16, 30, 9), (205, 120, 20, 24, 15),
            (60, 205, 34, 14, 10), (135, 205, 24, 16, 7), (-105, 60, 16, 30, 8), (115, 85, 18, 18, 6),
            (35, 95, 22, 14, 9), (-105, 125, 18, 18, 12)]
    for k, (bx, by, bw, bd, bh) in enumerate(blds):
        if clear(bx, by, max(bw, bd) / 2 + 3) and not on_service_road(bx, by, max(bw, bd) / 2 + 3):
            W.append(static_model(f'building_{k}', (bx, by, 0, 0, 0, 0),
                                  box_vis('b', (0, 0, bh / 2, 0, 0, 0), (bw, bd, bh),
                                          rnd.choice([(0.8, 0.75, 0.65), (0.7, 0.7, 0.72), (0.75, 0.6, 0.5)]))))
    tree = (cyl_vis('trunk', (0, 0, 1.5, 0, 0, 0), 0.22, 3.0, (0.4, 0.25, 0.1)) +
            '<visual name="crown"><pose>0 0 4 0 0 0</pose><geometry><sphere><radius>1.8</radius></sphere></geometry>'
            + mat(0.15, 0.5, 0.15) + '</visual>')
    placed = 0
    while placed < 70:
        x, y = rnd.uniform(-60, 190), rnd.uniform(-60, 150)
        if clear(x, y, 4.0) and not (33 < x < 77 and 19 < y < 45) and not on_service_road(x, y, 5):
            W.append(static_model(f'tree_{placed}', (x, y, 0, 0, 0, 0), tree))
            placed += 1

    # Moving traffic: cars driving round rectangular service roads off the track
    # (they cross the LiDAR's view, so SLAM has to cope with moving objects).
    if traffic:
        for k, ((x0, y0), (x1, y1), v, kind) in enumerate(TRAFFIC_LOOPS):
            body = vehicle_body(kind, CAR_COLOURS[k])
            wps = [(x0, y0, 0.0), (x1, y0, 0.0), (x1, y0, math.pi / 2), (x1, y1, math.pi / 2), (x1, y1, math.pi),
                   (x0, y1, math.pi), (x0, y1, -math.pi / 2), (x0, y0, -math.pi / 2), (x0, y0, 0.0)]
            t, prev, traj = 0.0, None, ''
            for (x, y, yaw) in wps:
                if prev:
                    d = math.hypot(x - prev[0], y - prev[1])
                    t += d / v if d > 0 else 1.0
                traj += f'<waypoint><time>{t:.2f}</time><pose>{x} {y} 0 0 0 {yaw:.4f}</pose></waypoint>'
                prev = (x, y)
            W.append(f'<actor name="traffic_{k}"><link name="link">{body}</link>'
                     f'<script><loop>true</loop><auto_start>true</auto_start>'
                     f'<trajectory id="{k}" type="drive">{traj}</trajectory></script></actor>\n')
    W.append('  </world>\n</sdf>\n')
    return ''.join(W)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--world', required=True)
    ap.add_argument('--route', required=True)
    ap.add_argument('--spacing', type=float, default=2.0)
    ap.add_argument('--no-traffic', action='store_true')
    ap.add_argument('--seed', type=int, default=3)
    ap.add_argument('--plot', help='optional PNG plan view of the track')
    a = ap.parse_args()

    raw, end = build_centreline()
    pts = add_elevation(raw)
    total = pts[-1][0]
    with open(a.world, 'w') as f:
        f.write(build_world(pts, not a.no_traffic, a.seed))
    wps = []
    s = 0.0
    while s <= total - 1.0:
        x, y, yaw, z = frame(pts, s)
        wps.append({'x': round(x, 3), 'y': round(y, 3), 'yaw': round(math.atan2(math.sin(yaw), math.cos(yaw)), 4),
                    'z': round(z, 3)})
        s += a.spacing
    with open(a.route, 'w') as f:
        f.write('# Generated by tools/make_test_track.py. Waypoints in the map frame (x, y m; yaw rad);\n'
                '# z is the road height, for information only (the map is 2D).\n')
        yaml.safe_dump({'source': 'test_track', 'route_length_m': round(total, 1), 'closed_loop': True,
                        'spawn': {'x': 0.0, 'y': 0.0, 'z': 0.05, 'yaw': 0.0}, 'waypoints': wps},
                       f, sort_keys=False, default_flow_style=None)
    for si, s0, L, H, g in HILLS:
        seg_len = LAYOUT[si][1]
        assert s0 + hill_len(L, H, g) < seg_len, f'hill on segment {si} does not fit'
    zs = [p[4] for p in pts]
    print(f'track {total:.0f} m, {len(wps)} waypoints, max height {max(zs):.1f} m, loop closes at '
          f'({end[0]:.2f}, {end[1]:.2f})')
    if a.plot:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(9, 7))
        sc = ax.scatter([p[1] for p in pts], [p[2] for p in pts], c=zs, s=4, cmap='viridis')
        fig.colorbar(sc, label='road height (m)')
        ax.set_aspect('equal'); ax.set_title(f'AVT test track, {total:.0f} m'); ax.grid(alpha=0.3)
        fig.savefig(a.plot, dpi=100, bbox_inches='tight')


if __name__ == '__main__':
    main()
