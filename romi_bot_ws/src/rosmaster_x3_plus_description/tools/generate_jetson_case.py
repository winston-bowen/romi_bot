#!/usr/bin/env python3
"""Generates meshes/visual/jetson_orin_case_a.dae: Waveshare's JETSON-ORIN-CASE-A with the Jetson Orin Nano Super
inside and its two antennas, from Waveshare's outline drawing (JETSON-ORIN-CASE-A-OD.pdf: 122 x 95 x 45 mm) and
photos; Waveshare publishes no CAD of the case. The origin is the centre of its underside, x across it, y along it,
and the side with the ports and the antenna jacks faces -x. The antennas' angles are as on this robot."""
import os

import numpy as np

from meshes import box, cylinder, rounded_box, tube, write_dae

OUTPUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "meshes", "visual", "jetson_orin_case_a.dae")
DEPTH, LENGTH, HEIGHT = 0.095, 0.122, 0.045
BACK, FRONT = -DEPTH / 2, DEPTH / 2
ANTENNA_LENGTH = 0.195


def main():
    black, dark, metal = (0.07, 0.07, 0.08), (0.02, 0.02, 0.02), (0.72, 0.72, 0.74)
    body = [rounded_box((0, 0, HEIGHT / 2), (DEPTH, LENGTH - 0.006, HEIGHT), 0.003)]
    # the end plates, and the cooling ribs along the ends of the extrusion
    for side in (-1, 1):
        body.append(rounded_box((0, side * (LENGTH / 2 - 0.0025), HEIGHT / 2), (DEPTH + 0.001, 0.005, HEIGHT + 0.001), 0.0015))
        for k in range(6):
            body.append(box((0, side * (LENGTH / 2 - 0.006), 0.006 + k * 0.0065), (DEPTH + 0.002, 0.0015, 0.0018)))
    # the lid's seams and the fan's grille
    seams = [box((0, y, HEIGHT + 0.0001), (DEPTH - 0.004, 0.0008, 0.0004)) for y in (-0.019, 0.019)]
    grille = [cylinder((0.004, -0.032, HEIGHT), (0.004, -0.032, HEIGHT + 0.0004), r, 32) for r in (0.0145,)]
    grille_rings = [cylinder((0.004, -0.032, HEIGHT + 0.0001), (0.004, -0.032, HEIGHT + 0.0006), r, 32) for r in (0.010,)]
    grille_hub = [cylinder((0.004, -0.032, HEIGHT + 0.0002), (0.004, -0.032, HEIGHT + 0.0008), 0.0055, 24)]
    # the back: power jack, DisplayPort, four USB-A, Ethernet, USB-C, and the antenna jacks near the top corners
    ports_dark = [cylinder((BACK, -0.044, 0.012), (BACK - 0.0015, -0.044, 0.012), 0.0042, 20),
                  box((BACK - 0.0006, -0.028, 0.010), (0.0014, 0.017, 0.0065)),
                  box((BACK - 0.0006, 0.026, 0.013), (0.0014, 0.016, 0.0135)),
                  box((BACK - 0.0006, 0.043, 0.008), (0.0014, 0.0092, 0.0034))]
    usb = []
    for y in (-0.010, 0.007):
        usb.append(box((BACK - 0.0006, y, 0.0135), (0.0014, 0.0135, 0.0150)))
    usb_tongues = [box((BACK - 0.0008, y, z), (0.0012, 0.0110, 0.0018)) for y in (-0.010, 0.007) for z in (0.0095, 0.0175)]
    jacks, hinges, whips = [], [], []
    for side in (-1, 1):
        y = side * 0.049
        jacks.append(cylinder((BACK, y, 0.033), (BACK - 0.009, y, 0.033), 0.0032, 20))
        hinges.append(cylinder((BACK - 0.009, y, 0.033), (BACK - 0.018, y, 0.033), 0.0050, 20))
        direction = np.array([-0.25, side * 0.5, 0.83])
        direction /= np.linalg.norm(direction)
        start = np.array([BACK - 0.014, y, 0.037])
        whips.append(tube([start, start + direction * ANTENNA_LENGTH * 0.75], 0.0062, 16))
        whips.append(tube([start + direction * ANTENNA_LENGTH * 0.75, start + direction * ANTENNA_LENGTH], 0.0048, 16))
    # the front: the vent slots and the power button
    vents = [box((FRONT + 0.0004, 0.004 + k * 0.0032 - 0.022, 0.022), (0.001, 0.0016, 0.013)) for k in range(15)]
    button = [cylinder((FRONT, -0.044, 0.024), (FRONT + 0.002, -0.044, 0.024), 0.0045, 24)]
    parts = [("case", black, np.concatenate(body)), ("seams", dark, np.concatenate(seams)),
             ("grille", dark, np.concatenate(grille)), ("grille_ring", black, np.concatenate(grille_rings)),
             ("grille_hub", dark, np.concatenate(grille_hub)), ("ports", dark, np.concatenate(ports_dark)),
             ("usb", (0.10, 0.30, 0.80), np.concatenate(usb)), ("usb_tongues", (0.9, 0.9, 0.9), np.concatenate(usb_tongues)),
             ("antenna_jacks", (0.83, 0.68, 0.25), np.concatenate(jacks)), ("antenna_hinges", dark, np.concatenate(hinges)),
             ("antennas", (0.05, 0.05, 0.05), np.concatenate(whips)), ("vents", dark, np.concatenate(vents)),
             ("power_button", metal, np.concatenate(button))]
    write_dae(OUTPUT, parts, "Generated from Waveshare's outline drawing and product photos",
              "https://files.waveshare.com/wiki/JETSON-ORIN-CASE-A/JETSON-ORIN-CASE-A-OD.pdf",
              "Waveshare JETSON-ORIN-CASE-A, 122 x 95 x 45 mm, with its two antennas")
    print(OUTPUT)


if __name__ == "__main__":
    main()
