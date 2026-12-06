#!/usr/bin/env python3
"""Converts Yahboom's STEP of the ROS expansion board (V3.0, from Yahboom's E15_ROS_Expansion_Board files) to
meshes/visual/driver_board.dae, in its STEP colours. Needs Open CASCADE's Python binding (pip install cadquery-ocp).

    convert_driver_board.py <board STEP> <work folder>

The STEP keeps all its parts in one surface model, and a few of its edges are malformed: Open CASCADE drops the
whole model, or crashes. So each shell gets a representation of its own, and each is transferred in a worker
process that is restarted past any shell that crashes it. The work folder keeps the transferred shells for reruns.
"""
import collections
import glob
import os
import re
import subprocess
import sys

import numpy as np

from meshes import write_dae

TOOLS = os.path.dirname(os.path.abspath(__file__))
OUTPUT = os.path.join(TOOLS, "..", "meshes", "visual", "driver_board.dae")
CLUSTER = 0.0003  # metres: vertices this close merge, which keeps the board's small parts' shapes

WORKER = r'''
import sys, numpy as np
from OCP.STEPControl import STEPControl_Reader
from OCP.Interface import Interface_Static
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.BRep import BRep_Tool
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
path, work, start = sys.argv[1], sys.argv[2], int(sys.argv[3])
reader = STEPControl_Reader(); Interface_Static.SetIVal_s("read.step.product.mode", 0)
reader.ReadFile(path); count = reader.NbRootsForTransfer() - 1
for index in range(start, count):
    open(f"{work}/progress.txt", "w").write(str(index))
    reader.ClearShapes()
    if not reader.TransferRoot(index + 2) or not reader.NbShapes(): continue
    shape = reader.OneShape(); BRepMesh_IncrementalMesh(shape, 0.08, False, 0.5, True)
    parts = []; faces = TopExp_Explorer(shape, TopAbs_FACE)
    while faces.More():
        face = TopoDS.Face(faces.Current()); faces.Next()
        location = TopLoc_Location(); mesh = BRep_Tool.Triangulation_s(face, location)
        if mesh is None: continue
        move = location.Transformation()
        nodes = np.array([[p.X(), p.Y(), p.Z()] for p in (mesh.Node(i).Transformed(move) for i in range(1, mesh.NbNodes() + 1))])
        index_array = np.array([mesh.Triangle(i).Get() for i in range(1, mesh.NbTriangles() + 1)]) - 1
        if face.Orientation() == TopAbs_REVERSED: index_array = index_array[:, [0, 2, 1]]
        parts.append(nodes[index_array] / 1000.0)
    if parts: np.save(f"{work}/shells/{index:05d}.npy", np.concatenate(parts).astype(np.float32))
open(f"{work}/progress.txt", "w").write("done")
'''


def parse(step_text):
    entities = {int(m.group(1)): m.group(2) for m in re.finditer(r"^#(\d+) ?=\s*(.*?);\s*$", step_text, re.M | re.S)}
    types = {k: re.match(r"\(?\s*([A-Z_0-9]+)", v).group(1) for k, v in entities.items()}
    return entities, types


def shell_colours(entities, types):
    """Each shell's most common face colour, following STYLED_ITEM to COLOUR_RGB."""
    references = lambda k: [int(x) for x in re.findall(r"#(\d+)", entities[k])]

    def colour(k, depth=0):
        if types.get(k) == "COLOUR_RGB":
            return tuple(float(x) for x in re.findall(r"[-0-9.E+]+(?=\s*[,)])", entities[k].split(",", 1)[1])[:3])
        for r in references(k) if depth < 8 else []:
            found = colour(r, depth + 1)
            if found:
                return found
    face_colour = {}
    for k, t in types.items():
        if t == "STYLED_ITEM" and types.get(references(k)[-1]) == "ADVANCED_FACE":
            face_colour[references(k)[-1]] = colour(references(k)[0])
    result = {}
    for k, t in types.items():
        if t in ("CLOSED_SHELL", "OPEN_SHELL"):
            counts = collections.Counter(face_colour.get(f) for f in references(k))
            counts.pop(None, None)
            result[k] = counts.most_common(1)[0][0] if counts else (0.5, 0.5, 0.5)
    return result


def simplify(triangles):
    keys = np.round(triangles.reshape(-1, 3) / CLUSTER).astype(np.int64)
    _, inverse = np.unique(keys, axis=0, return_inverse=True)
    sums = np.zeros((inverse.max() + 1, 3))
    np.add.at(sums, inverse.ravel(), triangles.reshape(-1, 3))
    centers = sums / np.bincount(inverse.ravel())[:, None]
    faces = inverse.reshape(-1, 3)
    faces = faces[(faces[:, 0] != faces[:, 1]) & (faces[:, 1] != faces[:, 2]) & (faces[:, 0] != faces[:, 2])]
    _, first = np.unique(np.sort(faces, axis=1), axis=0, return_index=True)
    return centers[faces[np.sort(first)]]


def main():
    source, work = sys.argv[1], sys.argv[2]
    os.makedirs(f"{work}/shells", exist_ok=True)
    text = open(source, "rb").read().decode("latin-1")
    model = re.search(r"#(\d+) = SHELL_BASED_SURFACE_MODEL \( 'NONE', \((.*?)\) \) ;", text, re.S)
    shells = [int(s) for s in re.findall(r"#(\d+)", model.group(2))]
    split = f"{work}/board_split.step"
    if not os.path.exists(split):
        top = max(int(x) for x in re.findall(r"^#(\d+) ?=", text, re.M))
        context = re.search(r"MANIFOLD_SURFACE_SHAPE_REPRESENTATION \( '[^']*', \( #%s, #\d+ \), (#\d+) \)" % model.group(1),
                            text).group(1)
        lines = []
        for i, shell in enumerate(shells):
            lines.append(f"#{top + 1 + 2 * i} = SHELL_BASED_SURFACE_MODEL ( 'NONE', ( #{shell} ) ) ;")
            lines.append(f"#{top + 2 + 2 * i} = MANIFOLD_SURFACE_SHAPE_REPRESENTATION ( 'shell', ( #{top + 1 + 2 * i} ), {context} ) ;")
        end = text.rindex("ENDSEC;")
        open(split, "wb").write((text[:end] + "\r\n".join(lines) + "\r\n" + text[end:]).encode("latin-1"))
    if not glob.glob(f"{work}/shells/*.npy"):
        start, skipped = 0, []
        while True:
            subprocess.run([sys.executable, "-c", WORKER, split, work, str(start)], stderr=subprocess.DEVNULL,
                           stdout=subprocess.DEVNULL)
            progress = open(f"{work}/progress.txt").read()
            if progress == "done":
                break
            skipped.append(int(progress))
            start = int(progress) + 1
        print("shells that crash Open CASCADE, left out:", skipped)

    colours = shell_colours(*parse(text.split("DATA;", 1)[1]))
    groups = collections.defaultdict(list)
    for path in sorted(glob.glob(f"{work}/shells/*.npy")):
        index = int(os.path.basename(path)[:5])
        groups[tuple(round(c, 3) for c in colours[shells[index]])].append(np.load(path).astype(float))
    every = np.concatenate([np.concatenate(g) for g in groups.values()]).reshape(-1, 3)
    # origin at the centre of the PCB's underside; x along its 85 mm side
    board = np.load(f"{work}/shells/00000.npy").reshape(-1, 3)
    origin = np.array([(board[:, 0].min() + board[:, 0].max()) / 2, (board[:, 1].min() + board[:, 1].max()) / 2,
                       board[:, 2].min()])
    parts = []
    for i, (colour, triangles) in enumerate(sorted(groups.items(), key=lambda kv: -sum(len(t) for t in kv[1]))):
        simplified = simplify(np.concatenate(triangles) - origin)
        if len(simplified):
            parts.append((f"part{i}", colour, simplified))
    write_dae(OUTPUT, parts, "Yahboom (source mechanical geometry)", "Yahboom E15_ROS_Expansion_Board, "
              "4.3D Model File/ROS robot expansion board_V3.0.STEP",
              "Tessellation of the ROS robot expansion board V3.0 STEP, in its colours, simplified to 0.3 mm")
    print(f"{OUTPUT}: {sum(len(p[2]) for p in parts)} triangles in {len(parts)} colours; "
          f"board extent {np.ptp(every, axis=0).round(4)} m")


if __name__ == "__main__":
    main()
