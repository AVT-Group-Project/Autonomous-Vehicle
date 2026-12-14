#!/usr/bin/env python3
"""Parametric CAD model of the AVT car: an F1-style open-wheel race car
(CadQuery / OpenCascade). Original design and livery, no team or sponsor marks.

Subteam 1 (Vehicle model) owns this file. Change a dimension below, re-run:
    pip install cadquery
    python3 avt_car_cad.py   # writes ../meshes/*.stl (metres, for Gazebo/RViz)
                             # and step/*.step (millimetres, for CAD tools)
Open step/car_assembly.step in FreeCAD, Fusion 360, SolidWorks or Onshape to see
the whole car with its wheels and colours; the other .step files are single parts.

Origin (0,0,0) = centre of the rear axle on the ground, x forward, z up,
the same as base_link in the URDF. Each part is its own mesh so it can get its
own colour in the simulator (see the materials in avt_car.urdf.xacro) and can
be pulled apart for an exploded view.
"""
import math
import os

import cadquery as cq

# ---- main dimensions (metres) ----
WHEELBASE = 3.0
TRACK = 1.55            # wheel centre to wheel centre, left-right
WHEEL_R = 0.36
FRONT_W = 0.30          # tyre widths
REAR_W = 0.38
RIM_R = 0.23
LIDAR_X = 1.10          # LiDAR sits on top of the airbox (roll hoop)
AIRBOX_TOP = 1.05

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'meshes')


def ellipse_loft(stations):
    """Loft through elliptical cross-sections: (x, width, height, z_centre)."""
    wp = None
    for i, (x, w, h, z) in enumerate(stations):
        if wp is None:
            wp = cq.Workplane('YZ', origin=(x, 0, z)).ellipse(w / 2, h / 2)
        else:
            dx = x - stations[i - 1][0]
            dz = z - stations[i - 1][3]
            wp = wp.workplane(offset=dx).center(0, dz).ellipse(w / 2, h / 2)
    return wp.loft(ruled=False)


def cyl_between(p0, p1, r):
    v = cq.Vector(*p1) - cq.Vector(*p0)
    return cq.Workplane().add(cq.Solid.makeCylinder(r, v.Length, cq.Vector(*p0), v.normalized()))


def chassis():
    """Monocoque: nose, survival cell, engine cover tapering to the gearbox."""
    st = [(-0.45, 0.20, 0.20, 0.36), (-0.10, 0.32, 0.30, 0.40), (0.60, 0.62, 0.52, 0.48),
          (1.20, 0.84, 0.56, 0.46), (1.90, 0.78, 0.50, 0.44), (2.60, 0.44, 0.38, 0.40),
          (3.30, 0.30, 0.22, 0.30), (3.70, 0.20, 0.13, 0.22)]
    body = ellipse_loft(st)
    # Cockpit opening.
    body = body.cut(cq.Workplane('XY', origin=(1.62, 0, 0.62)).box(0.75, 0.50, 0.30).edges('|Z').fillet(0.2))
    # Shark fin on the engine cover.
    fin = (cq.Workplane('XZ').polyline([(0.95, 0.70), (-0.30, 0.55), (-0.30, 0.66), (0.80, 0.92)]).close()
           .extrude(0.006, both=True))
    return body.union(fin)


def nose_tip():
    return ellipse_loft([(3.70, 0.20, 0.13, 0.22), (3.88, 0.14, 0.09, 0.18), (3.95, 0.06, 0.05, 0.17)])


def airbox():
    """Roll hoop / engine air intake behind the driver; the LiDAR sits on top."""
    ab = ellipse_loft([(0.55, 0.16, 0.20, 0.70), (0.90, 0.26, 0.38, 0.80), (1.20, 0.24, 0.36, 0.82)])
    intake = cq.Workplane('YZ', origin=(1.19, 0, 0.84)).ellipse(0.08, 0.10).extrude(-0.25)
    mount = cq.Workplane('XY', origin=(LIDAR_X, 0, 0.95)).circle(0.07).extrude(AIRBOX_TOP - 0.95)
    return ab.cut(intake).union(mount)


def sidepods():
    one = ellipse_loft([(1.75, 0.34, 0.36, 0.38), (1.20, 0.44, 0.40, 0.38), (0.55, 0.34, 0.30, 0.33),
                        (0.05, 0.14, 0.16, 0.28)])
    inlet = cq.Workplane('YZ', origin=(1.76, 0, 0.40)).rect(0.24, 0.20).extrude(-0.20)
    one = one.cut(inlet)
    return one.translate((0, 0.55, 0)).union(one.translate((0, -0.55, 0)))


def livery_stripes():
    """Orange accent stripes along the sidepods and the engine cover."""
    s = cq.Workplane('XY').box(0.9, 0.05, 0.012)
    left = s.translate((1.05, 0.55 + 0.12, 0.585)).rotate((1.05, 0.67, 0.585), (1.05, 0.67, 1.585), -6)
    right = s.translate((1.05, -0.55 - 0.12, 0.585)).rotate((1.05, -0.67, 0.585), (1.05, -0.67, 1.585), 6)
    spine = cq.Workplane('XY').box(1.1, 0.06, 0.012).translate((2.55, 0, 0.60))
    spine = spine.rotate((2.55, 0, 0.60), (2.55, 1, 0.60), 6)
    return left.union(right).union(spine)


def floor():
    pts = [(-0.30, -0.70), (2.0, -0.80), (2.55, -0.45), (2.75, -0.30), (2.75, 0.30), (2.55, 0.45),
           (2.0, 0.80), (-0.30, 0.70)]
    plate = cq.Workplane('XY', origin=(0, 0, 0.07)).polyline(pts).close().extrude(0.025)
    diffuser = (cq.Workplane('XZ').polyline([(-0.30, 0.07), (-0.62, 0.20), (-0.62, 0.22), (-0.30, 0.095)]).close()
                .extrude(0.55, both=True))
    return plate.union(diffuser)


def front_wing():
    x0 = WHEELBASE + 0.45
    span = 1.95
    main = cq.Workplane('XY').box(0.42, span, 0.025).translate((x0 + 0.21, 0, 0.09))
    main = main.rotate((x0, 0, 0.09), (x0, 1, 0.09), -4)
    flap1 = cq.Workplane('XY').box(0.20, span - 0.10, 0.018).translate((x0 + 0.05, 0, 0.15))
    flap1 = flap1.rotate((x0 + 0.05, 0, 0.15), (x0 + 0.05, 1, 0.15), -18)
    flap2 = cq.Workplane('XY').box(0.15, span - 0.14, 0.015).translate((x0 - 0.08, 0, 0.21))
    flap2 = flap2.rotate((x0 - 0.08, 0, 0.21), (x0 - 0.08, 1, 0.21), -30)
    w = main.union(flap1).union(flap2)
    for y in (span / 2, -span / 2):
        ep = (cq.Workplane('XZ').polyline([(x0 - 0.22, 0.05), (x0 + 0.45, 0.05), (x0 + 0.40, 0.20),
                                           (x0 - 0.18, 0.30)]).close().extrude(0.012, both=True)
              .translate((0, y, 0)))
        w = w.union(ep)
    for y in (0.08, -0.08):  # pylons up to the nose
        w = w.union(cyl_between((x0 + 0.15, y, 0.10), (x0 + 0.05, y, 0.20), 0.012))
    return w


def rear_wing():
    xc = -0.62
    span = 1.0
    main = cq.Workplane('XY').box(0.34, span, 0.025).translate((xc, 0, 0.80))
    main = main.rotate((xc, 0, 0.80), (xc, 1, 0.80), 8)
    drs = cq.Workplane('XY').box(0.22, span, 0.02).translate((xc - 0.05, 0, 0.92))
    drs = drs.rotate((xc - 0.05, 0, 0.92), (xc - 0.05, 1, 0.92), 25)
    beam = cq.Workplane('XY').box(0.18, span - 0.1, 0.02).translate((xc + 0.12, 0, 0.42))
    w = main.union(drs).union(beam)
    for y in (span / 2 + 0.006, -span / 2 - 0.006):
        ep = (cq.Workplane('XZ').polyline([(xc - 0.25, 0.35), (xc + 0.22, 0.35), (xc + 0.22, 0.98),
                                           (xc - 0.25, 1.02)]).close().extrude(0.012, both=True)
              .translate((0, y, 0)))
        w = w.union(ep)
    w = w.union(cq.Workplane('XY').box(0.12, 0.03, 0.45).translate((xc + 0.15, 0, 0.58)))  # swan neck pylon
    return w


def halo():
    ring = (cq.Workplane('XY', origin=(1.62, 0, 0.78)).rect(0.70, 0.74).extrude(0.035)
            .edges('|Z').fillet(0.30))
    inner = (cq.Workplane('XY', origin=(1.62, 0, 0.77)).rect(0.62, 0.66).extrude(0.06)
             .edges('|Z').fillet(0.26))
    h = ring.cut(inner).cut(cq.Workplane('XY').box(0.40, 1.0, 0.2).translate((1.20, 0, 0.80)))
    h = h.union(cyl_between((2.02, 0, 0.60), (1.95, 0, 0.80), 0.025))
    for y in (0.33, -0.33):
        h = h.union(cyl_between((1.30, y, 0.62), (1.32, y, 0.80), 0.022))
    return h


def suspension():
    s = None
    for y in (1, -1):
        hub_f = (WHEELBASE, y * (TRACK / 2 - FRONT_W / 2 - 0.05), WHEEL_R)
        hub_r = (0.0, y * (TRACK / 2 - REAR_W / 2 - 0.05), WHEEL_R)
        arms = [((WHEELBASE + 0.25, y * 0.12, 0.30), hub_f), ((WHEELBASE - 0.25, y * 0.20, 0.30), hub_f),
                ((WHEELBASE + 0.20, y * 0.10, 0.50), (hub_f[0], hub_f[1], hub_f[2] + 0.12)),
                ((WHEELBASE - 0.20, y * 0.18, 0.52), (hub_f[0], hub_f[1], hub_f[2] + 0.12)),
                ((0.25, y * 0.12, 0.30), hub_r), ((-0.25, y * 0.10, 0.30), hub_r),
                ((0.20, y * 0.12, 0.50), (hub_r[0], hub_r[1], hub_r[2] + 0.12)),
                ((-0.20, y * 0.10, 0.50), (hub_r[0], hub_r[1], hub_r[2] + 0.12))]
        for p0, p1 in arms:
            c = cyl_between(p0, p1, 0.015)
            s = c if s is None else s.union(c)
    return s


def helmet():
    head = cq.Workplane('XY').sphere(0.13).translate((1.45, 0, 0.73))
    visor = cq.Workplane('XY').box(0.05, 0.16, 0.05).translate((1.57, 0, 0.75))
    return head.union(visor)


def tyre(width):
    # Slick tyre, axis along Y, centred on the origin.
    return (cq.Workplane('XZ').circle(WHEEL_R).circle(RIM_R).extrude(width / 2, both=True)
            .edges().fillet(0.05))


def tyre_stripe(width):
    ring = cq.Workplane('XZ').circle(0.30).circle(0.28).extrude(0.004)
    return ring.translate((0, width / 2 + 0.003, 0)).union(ring.translate((0, -width / 2 + 0.001, 0)))


def rim(width):
    r = cq.Workplane('XZ').circle(RIM_R).circle(RIM_R - 0.03).extrude(width / 2 - 0.02, both=True)
    disc = cq.Workplane('XZ').circle(RIM_R).extrude(0.012, both=True)
    holes = cq.Workplane('XZ', origin=(0, 0.05, 0)).polarArray(0.14, 0, 360, 10).circle(0.035).extrude(0.1)
    nut = cq.Workplane('XZ').circle(0.05).extrude(width / 2 - 0.01, both=True)
    return r.union(disc.cut(holes)).union(nut)


def lidar():
    base = cq.Workplane('XY').circle(0.055).extrude(0.05)
    window = cq.Workplane('XY', origin=(0, 0, 0.05)).circle(0.050).extrude(0.03)
    cap = cq.Workplane('XY', origin=(0, 0, 0.08)).circle(0.055).extrude(0.02).edges('>Z').fillet(0.01)
    return base.union(window).union(cap)


PARTS = {
    'chassis': chassis, 'nose_tip': nose_tip, 'airbox': airbox, 'sidepods': sidepods,
    'stripes': livery_stripes, 'floor': floor, 'front_wing': front_wing, 'rear_wing': rear_wing,
    'halo': halo, 'suspension': suspension, 'helmet': helmet,
    'tyre_front': lambda: tyre(FRONT_W), 'tyre_rear': lambda: tyre(REAR_W),
    'stripe_front': lambda: tyre_stripe(FRONT_W), 'stripe_rear': lambda: tyre_stripe(REAR_W),
    'rim_front': lambda: rim(FRONT_W), 'rim_rear': lambda: rim(REAR_W), 'lidar': lidar,
}


COLOURS = {  # name: (r, g, b) for the FreeCAD assembly; same as the URDF materials
    'chassis': (0.06, 0.09, 0.22), 'airbox': (0.06, 0.09, 0.22), 'sidepods': (0.06, 0.09, 0.22),
    'nose_tip': (1.0, 0.45, 0.05), 'stripes': (1.0, 0.45, 0.05), 'halo': (0.35, 0.36, 0.38),
    'helmet': (0.95, 0.95, 0.95), 'lidar': (0.15, 0.15, 0.15),
}


def assembly(shapes):
    """Whole car, wheels in place, coloured: open car_assembly.step in FreeCAD."""
    asm = cq.Assembly(name='avt_f1_car')
    for name, shape in shapes.items():
        if name.startswith(('tyre', 'rim', 'stripe_')):
            continue
        asm.add(shape, name=name, color=cq.Color(*COLOURS.get(name, (0.07, 0.07, 0.08))))
    for axle, x, size, w in (('front', WHEELBASE, 'front', FRONT_W), ('rear', 0.0, 'rear', REAR_W)):
        for side, y in (('left', TRACK / 2), ('right', -TRACK / 2)):
            loc = cq.Location(cq.Vector(x, y, WHEEL_R))
            asm.add(shapes[f'tyre_{size}'], name=f'{axle}_{side}_tyre', loc=loc, color=cq.Color(0.05, 0.05, 0.05))
            asm.add(shapes[f'rim_{size}'], name=f'{axle}_{side}_rim', loc=loc, color=cq.Color(0.25, 0.25, 0.28))
            asm.add(shapes[f'stripe_{size}'], name=f'{axle}_{side}_stripe', loc=loc, color=cq.Color(1.0, 0.45, 0.05))
    asm.add(shapes['lidar'], name='lidar_on_car', loc=cq.Location(cq.Vector(LIDAR_X, 0, AIRBOX_TOP)),
            color=cq.Color(0.15, 0.15, 0.15))
    return asm


MM = 1000.0  # the model is in metres (as ROS wants); STEP files are written in mm for CAD tools


def main():
    os.makedirs(OUT, exist_ok=True)
    for f in os.listdir(OUT):
        if f.endswith(('.stl', '.step')):
            os.remove(os.path.join(OUT, f))
    shapes = {}
    for name, make in PARTS.items():
        shape = make()
        shapes[name] = shape
        # STL in metres for Gazebo/RViz.
        cq.exporters.export(shape, os.path.join(OUT, f'{name}.stl'), tolerance=0.003, angularTolerance=0.15)
        bb = shape.val().BoundingBox()
        print(f'{name:12s} {bb.xlen:.2f} x {bb.ylen:.2f} x {bb.zlen:.2f} m')
    cad_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'step')
    os.makedirs(cad_dir, exist_ok=True)
    for name, shape in shapes.items():
        cq.exporters.export(shape.val().scale(MM), os.path.join(cad_dir, f'{name}.step'))
    mm_shapes = {n: cq.Workplane().add(s.val().scale(MM)) for n, s in shapes.items()}
    global WHEELBASE, TRACK, WHEEL_R, LIDAR_X, AIRBOX_TOP
    saved = (WHEELBASE, TRACK, WHEEL_R, LIDAR_X, AIRBOX_TOP)
    WHEELBASE, TRACK, WHEEL_R, LIDAR_X, AIRBOX_TOP = (v * MM for v in saved)
    assembly(mm_shapes).save(os.path.join(cad_dir, 'car_assembly.step'))
    WHEELBASE, TRACK, WHEEL_R, LIDAR_X, AIRBOX_TOP = saved
    print('STEP (mm) written to', cad_dir)


if __name__ == '__main__':
    main()
