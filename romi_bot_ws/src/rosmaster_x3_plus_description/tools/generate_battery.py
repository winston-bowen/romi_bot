#!/usr/bin/env python3
"""Generates meshes/visual/zeee_4s_9000.dae: the Zeee 4S 9000 mAh 100C soft-case pack, 166 x 49.5 x 41 mm, from
Zeee's dimensions and product photos (Zeee publishes no CAD). The origin is the pack's centre, its length along y,
the label up and the leads leaving the -y end: the EC5 on its 10 AWG leads and the JST-XH balance plug lie on top,
as routed on the robot."""
import os

import numpy as np

from meshes import box, rounded_box, tube, write_dae

OUTPUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "meshes", "visual", "zeee_4s_9000.dae")
LENGTH, WIDTH, HEIGHT = 0.166, 0.0495, 0.041
END = -LENGTH / 2


def lead(x, radius):
    """A main lead: out of the end near the top, up, and back over the pack to the EC5."""
    return [(x, END + 0.002, 0.012), (x, END - 0.006, 0.014), (x, END - 0.009, 0.020), (x, END - 0.006, 0.026),
            (x, END + 0.004, HEIGHT / 2 + radius + 0.001), (x, END + 0.040, HEIGHT / 2 + radius + 0.001)]


def main():
    top = HEIGHT / 2
    parts = [
        ("pack", (0.05, 0.05, 0.06), rounded_box((0, 0, 0), (WIDTH, LENGTH, HEIGHT), 0.004)),
        # the label on top: Zeee's blue print over most of it
        ("label", (0.08, 0.24, 0.72), box((0, 0.004, top + 0.0002), (WIDTH - 0.008, LENGTH - 0.030, 0.0004))),
        ("label_light", (0.55, 0.75, 0.95), box((0.008, -0.020, top + 0.0005), (0.010, 0.070, 0.0004))),
        # the strap holding it to the chassis, around its length
        ("strap", (1.0, 0.40, 0.05), np.concatenate([
            box((0, 0, top + 0.0012), (0.020, LENGTH + 0.002, 0.0012)),
            box((0, 0, -top - 0.0012), (0.020, LENGTH + 0.002, 0.0012)),
            box((0, LENGTH / 2 + 0.0006, 0), (0.020, 0.0012, HEIGHT + 0.004)),
            box((0, -LENGTH / 2 - 0.0006, 0), (0.020, 0.0012, HEIGHT + 0.004))])),
        # 10 AWG: about 5.8 mm over the silicone
        ("red_lead", (0.85, 0.08, 0.06), tube(lead(-0.007, 0.0029), 0.0029)),
        ("black_lead", (0.06, 0.06, 0.06), tube(lead(0.007, 0.0029), 0.0029)),
        ("ec5", (0.12, 0.28, 0.85), np.concatenate([
            box((-0.0, END + 0.058, top + 0.0068), (0.026, 0.034, 0.012)),
            box((0, END + 0.078, top + 0.0068), (0.020, 0.008, 0.010))])),
    ]
    # the balance lead: five thin wires (red, then yellow) side by side, to the JST-XH plug
    for i, color in enumerate([(0.85, 0.1, 0.08)] + [(0.95, 0.75, 0.1)] * 4):
        x = 0.016 + i * 0.0016
        path = [(x, END + 0.002, 0.016), (x, END - 0.004, 0.020), (x, END + 0.002, top + 0.002), (x, END + 0.030, top + 0.002)]
        parts.append((f"balance_wire_{i + 1}", color, tube(path, 0.0007, 6)))
    parts.append(("jst_xh", (0.9, 0.9, 0.88), box((0.019, END + 0.036, top + 0.004), (0.016, 0.012, 0.0065))))
    write_dae(OUTPUT, parts, "Generated from Zeee's published dimensions and product photos",
              "https://zeeebattery.com/products/zeee-4s-lipo-battery-9000mah-14-8v-100c-ec5",
              "Zeee 4S 9000 mAh 14.8 V 100C soft case, EC5 and JST-XH, 166 x 49.5 x 41 mm, 725 g")
    print(OUTPUT)


if __name__ == "__main__":
    main()
