"""Shared helper: load the route file written by tools/osm_to_world.py."""
import yaml


def load_route(path):
    with open(path) as f:
        data = yaml.safe_load(f)
    return [(w['x'], w['y'], w['yaw']) for w in data['waypoints']]
