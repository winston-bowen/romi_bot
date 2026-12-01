#!/usr/bin/env python3
"""Generate meshes/sensors/imx219_wiring.dae, the stereo camera's cables.

The mesh holds two 15-pin CSI ribbons, from the IMX219-83 board to the Pi 5
CAM/DISP sockets, and a four-wire I2C lead, from the board to the Pi GPIO
header.  The URDF attaches it to camera1_link.

Units are millimetres relative to the top surface of the upper deck,
+X forward, +Y left.  Each cable is a list of control points joined by a
smooth spline:
  * the first points are offsets from CAMERA_ORIGIN, so they move with the camera;
  * the rest are fixed points on the route to the Pi.

If the camera moves, update CAMERA_ORIGIN to match camera1_to_parent in
romi_bot.urdf.xacro (minus top_deck_z), then check the first fixed point of each
route.  Run this script and rebuild romi_bot_description.

Requires numpy and scipy.
"""
import argparse
import xml.etree.ElementTree as E
from pathlib import Path

import numpy as np
from scipy.interpolate import CubicHermiteSpline
from scipy.spatial.transform import Rotation

# Centre of the camera PCB: back face flat on the front of the deck rim
# (deck_rim_front_x + stereo_pcb_thickness / 2), with the board's lower M2 holes
# in the rim's front slots (deck_rim_slot_z - stereo_mount_hole_z).
CAMERA_ORIGIN = np.array([82.41, 0.0, 4.45])

# Camera-relative: out of each FFC socket, then straight up for 4.1 mm.
LEFT_RIBBON_START = [(1.75, 30.05, 11.5), (1.75, 30.05, 15.6)]
RIGHT_RIBBON_START = [(1.75, -30.05, 11.5), (1.75, -30.05, 15.6)]
# Up over the lidar's front posts, along the left side, into the Pi CAM/DISP socket.
LEFT_RIBBON_ROUTE = [
    (83.7, 30.5, 28.5), (79, 32.7, 38), (67, 38, 39), (48, 43, 36.2), (30, 44, 30),
    (11, 45, 28), (1, 43, 30.8), (-3.4, 37, 33.6), (-3.2, 30, 36.5), (-1.8, 23, 37),
    (-2.2, 16, 36.8), (-7.4, 12.8, 37.4), (-13.5, 12.6, 36), (-13.5, 12.6, 32.9),
    (-13.5, 12.6, 30.55)]
RIGHT_RIBBON_ROUTE = [
    (83.7, -30.6, 28), (79, -33.3, 37), (66, -36.8, 38), (48, -34, 34.3), (35, -24.2, 30),
    (24, -14, 28.6), (13, -8.2, 29.6), (1, -7.5, 32), (-7.5, -5.8, 36.8),
    (-13.5, -2.4, 38.3), (-13.5, 3.3, 37.0), (-13.5, 6.4, 34.2), (-13.5, 6.4, 30.55)]

# Camera-relative: out of the I2C socket, up, and back over the top edge of the board.
LEAD_START = [(3.6, 0, 13.0), (3.6, 0, 16.0), (2.0, -1, 18.1)]
# Between the lidar's front posts, under the lidar, round the right side to the GPIO header.
LEAD_ROUTE = [
    (76, -3, 22.5), (67, -6.5, 21), (54, -9.5, 18.5), (45, -14.5, 16), (36, -24, 12),
    (24, -37.8, 11.2), (11, -44, 16), (-5, -47, 24), (-27, -48, 31), (-48, -48, 35),
    (-59, -46.5, 38), (-64, -41, 39), (-64, -35, 40), (-61, -31.6, 40), (-57.5, -31.6, 38),
    (-57.5, -31.6, 36)]
CAMERA_PLUG = ((3.6, 0.0, 12.65), (3.1, 8.0, 3.3))           # camera-relative centre, size
GPIO_PLUG = ((-57.5, -31.6, 33.6), (4.8, 7.35, 6.2))         # fixed centre, size

COLORS = {'ribbon': (.69, .30, .088), 'black': (.048, .050, .058), 'white': (.8, .78, .66),
          'red': (.55, .08, .07), 'yellow': (.66, .51, .13), 'blue': (.13, .25, .39)}


class MeshBuilder:
    """Vertices and faces per material. A smoothing group per face keeps hard edges."""

    def __init__(self):
        self.geo = {name: [[], []] for name in COLORS}
        self.groups = {name: [] for name in COLORS}

    def section_mesh(self, mat, rings):
        """Join consecutive cross-section rings (n x k x 3) into a closed tube."""
        vertices, faces = self.geo[mat]
        start = len(vertices)
        n, k, _ = rings.shape
        vertices.extend(rings.reshape(-1, 3).tolist())
        for i in range(n - 1):
            for j in range(k):
                a, b = start + i * k + j, start + i * k + (j + 1) % k
                faces.extend([(a, b, a + k), (b, b + k, a + k)])
                self.groups[mat].extend([j if k == 4 else -1] * 2)
        faces.extend((start, start + j + 1, start + j) for j in range(1, k - 1))
        end = start + (n - 1) * k
        faces.extend((end, end + j, end + j + 1) for j in range(1, k - 1))
        self.groups[mat].extend([-2] * (k - 2) + [-3] * (k - 2))

    def box(self, mat, center, size):
        x, y, z = np.array(size) / 2
        rings = np.array([[[x, y, h], [-x, y, h], [-x, -y, h], [x, -y, h]] for h in (-z, z)]) + center
        self.section_mesh(mat, rings)


def smooth(path, step=1):
    """Resample the control points along a C1 spline.

    Returns the points, unit tangents and the normalised arc parameter."""
    p = np.asarray(path, float)
    d = np.linalg.norm(np.diff(p, axis=0), axis=1)
    t = np.r_[0, d.cumsum()]
    tangent = np.vstack([(p[1] - p[0]) / d[0], (p[2:] - p[:-2]) / (d[1:] + d[:-1])[:, None],
                         (p[-1] - p[-2]) / d[-1]])
    f = CubicHermiteSpline(t, p, tangent)
    q = np.linspace(0, t[-1], int(t[-1] / step) + 1)
    T = f(q, 1)
    T /= np.linalg.norm(T, axis=1)[:, None]
    return f(q), T, q / t[-1]


def triad(T, seed):
    w = seed - (seed * T).sum(1)[:, None] * T
    w /= np.linalg.norm(w, axis=1)[:, None]
    return w, np.cross(T, w)


def add_ribbon(mesh, path):
    p, T, s = smooth(path, 1.8)
    # Parallel-transport the ribbon's width axis, which starts along +Y in the
    # FFC socket, so the ribbon bends without twisting.
    w = np.empty_like(T)
    w[0] = [0, 1, 0]
    for i in range(1, len(T)):
        axis = np.cross(T[i - 1], T[i])
        length = np.linalg.norm(axis)
        angle = np.arctan2(length, T[i - 1] @ T[i])
        w[i] = Rotation.from_rotvec(axis * angle / max(length, 1e-10)).apply(w[i - 1])
    # Over the last part, twist the width axis gradually to +/-X for the Pi sockets.
    goal = np.array([1, 0, 0]) * (1 if w[-1, 0] > 0 else -1)
    twist = np.arctan2(T[-1] @ np.cross(w[-1], goal), w[-1] @ goal)
    w = Rotation.from_rotvec((twist * (3 * s * s - 2 * s**3))[:, None] * T).apply(w)
    h = np.cross(T, w)
    width = 15.5 - 4 * np.clip((s - .67) / .22, 0, 1)  # narrows to the 22-pin Pi end
    rings = np.array([p + i * (width / 2)[:, None] * w + j * .16 * h
                      for i, j in [(1, 1), (-1, 1), (-1, -1), (1, -1)]]).transpose(1, 0, 2)
    mesh.section_mesh('ribbon', rings)


def add_lead(mesh, path):
    # Four round wires side by side.
    p, T, s = smooth(path, 2.)
    w, h = triad(T, np.tile([0, 1., 0], (len(s), 1)))
    angles = np.linspace(0, 2 * np.pi, 9)[:-1]
    for i, mat in enumerate(['black', 'blue', 'yellow', 'red']):
        center = p + (i - 1.5) * 1.00 * w
        rings = np.array([center + .52 * np.cos(a) * w + .52 * np.sin(a) * h
                          for a in angles]).transpose(1, 0, 2)
        mesh.section_mesh(mat, rings)


def write_collada(mesh, dst):
    def el(parent, tag, txt=None, **att):
        node = E.SubElement(parent, tag, **att)
        if txt is not None:
            node.text = txt
        return node

    r = E.Element('COLLADA', version='1.4.1', xmlns='http://www.collada.org/2005/11/COLLADASchema')
    asset = el(r, 'asset')
    el(el(asset, 'contributor'), 'authoring_tool', 'Romi stereo cable routing')
    el(asset, 'title', 'Camera wiring')
    el(asset, 'unit', name='meter', meter='1')
    el(asset, 'up_axis', 'Z_UP')
    effects = el(r, 'library_effects')
    mats = el(r, 'library_materials')
    gs = el(r, 'library_geometries')
    scene = el(el(r, 'library_visual_scenes'), 'visual_scene', id='Scene', name='Scene')
    for m, (vs, fs) in mesh.geo.items():
        if not vs:
            continue
        tech = el(el(el(effects, 'effect', id=m + '-fx'), 'profile_COMMON'), 'technique', sid='common')
        lam = el(tech, 'phong')
        color = ' '.join(str(v) for v in (*COLORS[m], 1.))
        el(el(lam, 'ambient'), 'color', color)
        el(el(lam, 'diffuse'), 'color', color)
        el(el(lam, 'specular'), 'color', '0.08 0.08 0.08 1')
        el(el(lam, 'shininess'), 'float', '12')
        el(el(mats, 'material', id=m + '-mat', name=m), 'instance_effect', url='#' + m + '-fx')
        g = el(gs, 'geometry', id=m + '-mesh', name=m)
        gm = el(g, 'mesh')
        # Vertices in camera1_link, in metres.
        arr = (np.array(vs) - CAMERA_ORIGIN) / 1000.
        src = el(gm, 'source', id=m + '-coords')
        el(src, 'float_array', ' '.join(f'{v:.7f}' for v in arr.flatten()), id=m + '-array',
           count=str(3 * len(vs)))
        acc = el(el(src, 'technique_common'), 'accessor', source='#' + m + '-array',
                 count=str(len(vs)), stride='3')
        for axis in 'XYZ':
            el(acc, 'param', type='float', name=axis)
        el(el(gm, 'vertices', id=m + '-vertices'), 'input', semantic='POSITION', source='#' + m + '-coords')
        tris = el(gm, 'triangles', count=str(len(fs)), material=m)
        el(tris, 'input', semantic='VERTEX', source='#' + m + '-vertices', offset='0')
        # Normals are averaged per vertex within each smoothing group.
        normal_src = E.Element('source', id=m + '-norms')
        gm.insert(1, normal_src)
        tri = arr[np.asarray(fs)]
        area_normals = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        normal_keys, normal_ix = {}, []
        for face, group in zip(fs, mesh.groups[m]):
            normal_ix.append([normal_keys.setdefault((vertex, group), len(normal_keys)) for vertex in face])
        norm = np.zeros((len(normal_keys), 3))
        np.add.at(norm, np.asarray(normal_ix).reshape(-1), np.repeat(area_normals, 3, axis=0))
        norm /= np.linalg.norm(norm, axis=1)[:, None]
        assert np.isfinite(norm).all()
        el(normal_src, 'float_array', ' '.join(f'{n:.5f}' for n in norm.flat), id=m + '-norm-arr',
           count=str(3 * len(norm)))
        nacc = el(el(normal_src, 'technique_common'), 'accessor', source='#' + m + '-norm-arr',
                  count=str(len(norm)), stride='3')
        for axis in 'XYZ':
            el(nacc, 'param', name=axis, type='float')
        el(tris, 'input', semantic='NORMAL', source='#' + m + '-norms', offset='1')
        el(tris, 'p', ' '.join(f'{v} {n}' for face, ns in zip(fs, normal_ix) for v, n in zip(face, ns)))
        inst = el(el(scene, 'node', id=m + '-node'), 'instance_geometry', url='#' + m + '-mesh')
        el(el(el(inst, 'bind_material'), 'technique_common'), 'instance_material', symbol=m,
           target='#' + m + '-mat')
    el(el(r, 'scene'), 'instance_visual_scene', url='#Scene')
    E.indent(r)
    E.ElementTree(r).write(dst, encoding='utf-8', xml_declaration=True)


def main():
    default = Path(__file__).resolve().parent.parent / 'meshes' / 'sensors' / 'imx219_wiring.dae'
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('output', nargs='?', type=Path, default=default)
    args = parser.parse_args()

    def on_camera(points):
        return [tuple(CAMERA_ORIGIN + p) for p in points]

    mesh = MeshBuilder()
    add_ribbon(mesh, on_camera(LEFT_RIBBON_START) + LEFT_RIBBON_ROUTE)
    add_ribbon(mesh, on_camera(RIGHT_RIBBON_START) + RIGHT_RIBBON_ROUTE)
    add_lead(mesh, on_camera(LEAD_START) + LEAD_ROUTE)
    mesh.box('white', CAMERA_ORIGIN + CAMERA_PLUG[0], CAMERA_PLUG[1])
    mesh.box('black', GPIO_PLUG[0], GPIO_PLUG[1])
    write_collada(mesh, args.output)
    print(args.output, args.output.stat().st_size, 'bytes')


if __name__ == '__main__':
    main()
