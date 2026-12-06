#!/usr/bin/env python3
"""Generates meshes/visual/hp60c_mount.dae: what holds the Nuwa-HP60C on the arm's wrist, in camera_link's frame
(x forward, z away from the arm, the origin at the camera body's centre). From the camera down to the wrist:
Yahboom's angle-adjustable bracket (bent 2 mm sheet, 55 mm wide, 31.5 mm tall) hinged in its fixed base
(61.5 x 20 x 10 mm), both from Yahboom's bracket drawing; then Yahboom's L-shaped camera plate, on four brass
standoffs and a round plate on the wrist, estimated from photos of the robot."""
import os

import numpy as np

from meshes import box, cylinder, hull, write_dae

OUTPUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "meshes", "visual", "hp60c_mount.dae")
CAMERA_BOTTOM = -0.0095  # the camera's 19 mm face, centred on the origin
BASE_TOP, BASE_BOTTOM = -0.041, -0.051  # the bracket's 31.5 mm, then the fixed base's 10 mm
PLATE_FOOT = -0.086  # the L plate's foot, under its estimated 35 mm upright
WRIST = -0.103  # the round plate's underside, on the wrist


def main():
    black, slot, brass, steel = (0.06, 0.06, 0.07), (0.01, 0.01, 0.01), (0.80, 0.62, 0.25), (0.75, 0.75, 0.77)
    bracket = [
        box((-0.004, 0, CAMERA_BOTTOM - 0.001), (0.016, 0.033, 0.002)),  # under the camera, its four M2 holes
        # the bend down at the back, widening from 33 to 55 mm
        hull([(x, y * w / 2, z) for x in (-0.014, -0.012) for y in (-1, 1)
              for z, w in ((CAMERA_BOTTOM - 0.002, 0.033), (-0.020, 0.055))]),
        box((-0.007, 0, -0.020), (0.016, 0.055, 0.002)),  # the step forward
        box((0.000, 0, -0.033), (0.002, 0.055, 0.026)),  # the plate down into the base, to the hinge
    ]
    slots = [box((0.0012, 0, -0.030), (0.0006, 0.036, 0.009))]
    base = [box((0, side * 0.02435, (BASE_TOP + BASE_BOTTOM) / 2), (0.020, 0.0128, 0.010)) for side in (-1, 1)]
    base += [box((0, 0, BASE_BOTTOM + 0.001), (0.020, 0.036, 0.002)),  # the recess's floor
             box((-0.009, 0, BASE_BOTTOM + 0.0055), (0.002, 0.036, 0.009))]  # and its back wall
    pins = [cylinder((0.0035, side * 0.021, BASE_TOP + 0.0028), (0.0035, side * 0.034, BASE_TOP + 0.0028), 0.0028)
            for side in (-1, 1)]
    plate = [box((-0.002, 0, (BASE_BOTTOM + PLATE_FOOT) / 2), (0.003, 0.035, BASE_BOTTOM - PLATE_FOOT)),
             box((0.013, 0, PLATE_FOOT - 0.0015), (0.032, 0.035, 0.003)),
             hull([(x, y, z) for y in (-0.0015, 0.0015) for x, z in ((0, PLATE_FOOT), (0, PLATE_FOOT + 0.020),
                                                                     (0.020, PLATE_FOOT))])]  # the gusset
    standoffs = [cylinder((0.013 + dx, dy, PLATE_FOOT - 0.003), (0.013 + dx, dy, WRIST + 0.002), 0.0028, 6)
                 for dx in (-0.008, 0.008) for dy in (-0.008, 0.008)]
    disc = [cylinder((0.013, 0, WRIST + 0.002), (0.013, 0, WRIST), 0.016, 32)]
    parts = [("bracket", black, np.concatenate(bracket)), ("bracket_slot", slot, np.concatenate(slots)),
             ("fixed_base", black, np.concatenate(base)), ("hinge_pins", steel, np.concatenate(pins)),
             ("camera_plate", black, np.concatenate(plate)), ("standoffs", brass, np.concatenate(standoffs)),
             ("wrist_plate", black, np.concatenate(disc))]
    write_dae(OUTPUT, parts, "Generated from Yahboom's HP60C bracket drawing and photos of the robot",
              "https://www.yahboom.store/products/hp60c",
              "HP60C angle-adjustable bracket and fixed base, Yahboom camera plate, standoffs and wrist plate")
    print(OUTPUT)


if __name__ == "__main__":
    main()
