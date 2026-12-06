"""Shapes as triangle arrays (N x 3 x 3, metres) and a COLLADA writer with one material per part, for the
generated meshes of this package (Gazebo and RViz both load COLLADA with its colours)."""
import datetime

import numpy as np
from scipy.spatial import ConvexHull


def hull(points):
    """The convex hull of the points, its triangles facing outward."""
    points = np.asarray(points, dtype=float)
    shape = ConvexHull(points)
    triangles = points[shape.simplices]
    center = points.mean(axis=0)
    normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    inward = np.einsum("ij,ij->i", normals, triangles.mean(axis=1) - center) < 0
    triangles[inward] = triangles[inward][:, [0, 2, 1]]
    return triangles


def box(center, size):
    center, half = np.asarray(center, float), np.asarray(size, float) / 2
    return hull([center + half * [x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)])


def rounded_box(center, size, radius, segments=6):
    """A box with its edges and corners rounded by the radius."""
    center, inner = np.asarray(center, float), np.asarray(size, float) / 2 - radius
    angles = np.linspace(0, np.pi / 2, segments)
    corner = np.array([[np.cos(a) * np.cos(b), np.sin(a) * np.cos(b), np.sin(b)] for a in angles for b in angles])
    points = [center + inner * [x, y, z] + radius * corner * [x, y, z]
              for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]
    return hull(np.concatenate(points))


def cylinder(start, end, radius, segments=16):
    start, end = np.asarray(start, float), np.asarray(end, float)
    axis = (end - start) / np.linalg.norm(end - start)
    side = np.cross(axis, [1, 0, 0] if abs(axis[0]) < 0.9 else [0, 1, 0])
    side /= np.linalg.norm(side)
    up = np.cross(axis, side)
    ring = [radius * (np.cos(a) * side + np.sin(a) * up) for a in np.linspace(0, 2 * np.pi, segments, endpoint=False)]
    return hull([p + r for p in (start, end) for r in ring])


def tube(path, radius, segments=10):
    """A round wire along the path's points, as joined cylinders."""
    path = np.asarray(path, float)
    return np.concatenate([cylinder(a, b, radius, segments) for a, b in zip(path[:-1], path[1:])])


def write_dae(filename, parts, author, source, subject):
    """parts: (name, (r, g, b), triangles) with names unique; colours 0..1."""
    effects, materials, geometries, nodes = [], [], [], []
    for name, color, triangles in parts:
        triangles = np.asarray(triangles, dtype=float).reshape(-1, 3, 3)
        vertices, index = np.unique(np.round(triangles.reshape(-1, 3), 6), axis=0, return_inverse=True)
        index = index.reshape(-1, 3)
        normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
        normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-12)
        rgb = " ".join(f"{c:.3f}" for c in color)
        effects.append(f'<effect id="{name}-effect"><profile_COMMON><technique sid="common"><lambert>'
                       f'<diffuse><color>{rgb} 1</color></diffuse></lambert></technique></profile_COMMON></effect>')
        materials.append(f'<material id="{name}-material" name="{name}"><instance_effect url="#{name}-effect"/></material>')
        positions = " ".join(f"{v:.6g}" for v in vertices.ravel())
        normal_values = " ".join(f"{v:.4g}" for v in normals.ravel())
        primitives = " ".join(f"{a} {i} {b} {i} {c} {i}" for i, (a, b, c) in enumerate(index))
        geometries.append(
            f'<geometry id="{name}-mesh" name="{name}"><mesh>'
            f'<source id="{name}-positions"><float_array id="{name}-positions-array" count="{vertices.size}">{positions}'
            f'</float_array><technique_common><accessor source="#{name}-positions-array" count="{len(vertices)}" stride="3">'
            '<param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/>'
            '</accessor></technique_common></source>'
            f'<source id="{name}-normals"><float_array id="{name}-normals-array" count="{normals.size}">{normal_values}'
            f'</float_array><technique_common><accessor source="#{name}-normals-array" count="{len(normals)}" stride="3">'
            '<param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/>'
            '</accessor></technique_common></source>'
            f'<vertices id="{name}-vertices"><input semantic="POSITION" source="#{name}-positions"/></vertices>'
            f'<triangles material="{name}-material" count="{len(index)}">'
            f'<input semantic="VERTEX" source="#{name}-vertices" offset="0"/>'
            f'<input semantic="NORMAL" source="#{name}-normals" offset="1"/><p>{primitives}</p></triangles>'
            '</mesh></geometry>')
        nodes.append(f'<node id="{name}" name="{name}"><instance_geometry url="#{name}-mesh"><bind_material>'
                     f'<technique_common><instance_material symbol="{name}-material" target="#{name}-material"/>'
                     '</technique_common></bind_material></instance_geometry></node>')
    today = datetime.date.today().isoformat() + "T00:00:00Z"
    with open(filename, "w") as dae:
        dae.write(
            '<?xml version="1.0" encoding="utf-8"?>\n'
            '<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">\n'
            f'<asset><contributor><author>{author}</author><authoring_tool>rosmaster_x3_plus_description/tools'
            f'</authoring_tool><source_data>{source}</source_data></contributor><created>{today}</created>'
            f'<modified>{today}</modified><subject>{subject}</subject><unit name="meter" meter="1"/>'
            '<up_axis>Z_UP</up_axis></asset>\n'
            f'<library_effects>{"".join(effects)}</library_effects>\n'
            f'<library_materials>{"".join(materials)}</library_materials>\n'
            f'<library_geometries>{"".join(geometries)}</library_geometries>\n'
            f'<library_visual_scenes><visual_scene id="scene">{"".join(nodes)}</visual_scene></library_visual_scenes>\n'
            '<scene><instance_visual_scene url="#scene"/></scene>\n</COLLADA>\n')
