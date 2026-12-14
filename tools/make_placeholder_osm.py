#!/usr/bin/env python3
"""Generate a FAKE campus as an OpenStreetMap (.osm) file.

PLACEHOLDER ONLY. It stands in for the real campus until we export the real
one from openstreetmap.org. It uses the same format as a real export, so the
rest of the pipeline (osm_to_world.py -> Gazebo -> SLAM -> Nav2) does not change.

Layout (metres, x east / y north): a 180 m x 110 m ring road with a cross road,
buildings lining both sides, and trees. Route: "Main Gate" (south-west corner)
to "Library" (north-east).
"""
import argparse
import math
import random

LAT0, LON0 = 0.0, 0.0  # deliberately not a real campus
R = 6378137.0


def to_ll(x, y):
    lat = LAT0 + math.degrees(y / R)
    lon = LON0 + math.degrees(x / (R * math.cos(math.radians(LAT0))))
    return lat, lon


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-o', '--output', default='data/placeholder_campus.osm')
    args = ap.parse_args()
    random.seed(7)
    nodes, ways = [], []
    nid = [0]
    wid = [0]

    def node(x, y, tags=None):
        nid[0] += 1
        nodes.append((nid[0], *to_ll(x, y), tags or {}))
        return nid[0]

    def way(refs, tags):
        wid[0] += 1
        ways.append((wid[0], refs, tags))

    def road(points, tags, step=10.0):
        refs = []
        for (x0, y0), (x1, y1) in zip(points[:-1], points[1:]):
            n = max(1, int(math.hypot(x1 - x0, y1 - y0) // step))
            for i in range(n):
                t = i / n
                refs.append(node(x0 + t * (x1 - x0), y0 + t * (y1 - y0)))
        refs.append(node(*points[-1]))
        way(refs, tags)
        return refs

    W, H = 180.0, 110.0
    # Ring road split into 4 ways sharing corner nodes is overkill; one closed way
    # plus a cross road that shares nodes is enough for routing.
    south = road([(0, 0), (W, 0)], {'highway': 'service', 'name': 'South Road'})
    east = road([(W, 0), (W, H)], {'highway': 'service', 'name': 'East Road'})
    north = road([(W, H), (0, H)], {'highway': 'service', 'name': 'North Road'})
    west = road([(0, H), (0, 0)], {'highway': 'service', 'name': 'West Road'})
    cross = road([(90, 0), (90, H)], {'highway': 'service', 'name': 'Central Avenue'})
    # Join shared corners so the road graph is connected: reuse ids.
    def merge(keep, drop):
        for _, refs, _ in ways:
            for i, r in enumerate(refs):
                if r == drop:
                    refs[i] = keep
    merge(south[-1], east[0]); merge(east[-1], north[0]); merge(north[-1], west[0]); merge(west[-1], south[0])
    mid_s = min(south, key=lambda r: abs(nodes[r - 1][2] - to_ll(90, 0)[1]))
    mid_n = min(north, key=lambda r: abs(nodes[r - 1][2] - to_ll(90, H)[1]))
    merge(mid_s, cross[0]); merge(mid_n, cross[-1])

    def building(cx, cy, w, h, name, levels):
        pts = [(cx - w / 2, cy - h / 2), (cx + w / 2, cy - h / 2), (cx + w / 2, cy + h / 2), (cx - w / 2, cy + h / 2)]
        refs = [node(x, y) for x, y in pts]
        way(refs + [refs[0]], {'building': 'university', 'name': name, 'building:levels': str(levels)})

    blds = [
        # inside the ring
        (25, 22, 30, 18, 'Admin Block', 3), (65, 22, 30, 18, 'Lecture Hall A', 2),
        (25, 88, 30, 18, 'Hostel 1', 4), (65, 88, 30, 18, 'Hostel 2', 4),
        (115, 22, 30, 18, 'Workshop', 1), (155, 22, 30, 18, 'Lecture Hall B', 2),
        (115, 88, 30, 18, 'Canteen', 1), (155, 88, 30, 18, 'Library', 3),
        (45, 55, 40, 20, 'Main Building', 4), (135, 55, 40, 20, 'Engineering Block', 3),
        # outside the ring
        (40, -20, 50, 14, 'Sports Complex', 2), (130, -20, 50, 14, 'Auditorium', 2),
        (200, 30, 14, 40, 'Labs East', 2), (200, 85, 14, 30, 'Research Centre', 3),
        (60, 130, 60, 14, 'Staff Quarters', 2), (140, 130, 50, 14, 'Medical Centre', 1),
        (-20, 55, 14, 60, 'Parking Shed', 1),
    ]
    for b in blds:
        building(*b)
    for _ in range(45):  # trees along the roads give the LiDAR extra features
        side = random.choice(['s', 'n', 'e', 'w', 'c'])
        d = random.choice([-6, 6])
        if side == 's':
            x, y = random.uniform(5, W - 5), d
        elif side == 'n':
            x, y = random.uniform(5, W - 5), H + d
        elif side == 'e':
            x, y = W + d, random.uniform(5, H - 5)
        elif side == 'w':
            x, y = d, random.uniform(5, H - 5)
        else:
            x, y = 90 + d, random.uniform(5, H - 5)
        node(x, y, {'natural': 'tree'})
    node(0, 0, {'name': 'Main Gate', 'avt:route': 'start'})
    node(W - 5, H, {'name': 'Library entrance', 'avt:route': 'end'})

    with open(args.output, 'w') as f:
        f.write("<?xml version='1.0' encoding='UTF-8'?>\n<osm version='0.6' generator='avt placeholder'>\n")
        for i, lat, lon, tags in nodes:
            if tags:
                f.write(f"  <node id='{i}' lat='{lat:.9f}' lon='{lon:.9f}'>\n")
                for k, v in tags.items():
                    f.write(f"    <tag k='{k}' v='{v}'/>\n")
                f.write('  </node>\n')
            else:
                f.write(f"  <node id='{i}' lat='{lat:.9f}' lon='{lon:.9f}'/>\n")
        for i, refs, tags in ways:
            f.write(f"  <way id='{i}'>\n")
            for r in refs:
                f.write(f"    <nd ref='{r}'/>\n")
            for k, v in tags.items():
                f.write(f"    <tag k='{k}' v='{v}'/>\n")
            f.write('  </way>\n')
        f.write('</osm>\n')
    print(f'wrote {args.output}: {len(nodes)} nodes, {len(ways)} ways')


if __name__ == '__main__':
    main()
