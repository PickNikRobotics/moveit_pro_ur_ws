#!/usr/bin/env python3
"""Lengthen a 2F-85 finger-tip mesh along its finger axis.

Every vertex past a cut plane (coordinate >= cut on the given axis) moves by the extension
along that axis; vertices before it stay. Triangles that cross the plane stretch, so a
watertight mesh stays watertight and the triangle count does not change. Pick the cut in a
band with no vertices, between the pivot bosses and the pad: the pivots stay where the
linkage needs them and the flat pad face gets longer, which is what a longer machined tip
looks like. See design_docs/robotiq_2f85_finger_extensions.md.

Stdlib only, so it runs at package build time with no extra dependencies.

    stretch_finger_tip_stl.py IN.stl OUT.stl --axis z --cut-mm 31 --extension-mm 20 [--scale 1]

--cut-mm and --extension-mm are in millimetres whatever the mesh's units; --scale is the mesh's
metres per unit (0.001 for a mesh in millimetres). The cut must not land on a vertex: the script
stops if any vertex lies within half a millimetre of it, so a re-exported mesh with different geometry fails loudly instead of
tearing the pivots.
"""

import argparse
import struct
import sys
from pathlib import Path

AXES = {"x": 0, "y": 1, "z": 2}


def read_stl(path):
    data = Path(path).read_bytes()
    if len(data) >= 84:
        count = struct.unpack("<I", data[80:84])[0]
        if 84 + 50 * count == len(data):
            triangles = []
            for i in range(count):
                values = struct.unpack("<12f", data[84 + 50 * i : 84 + 50 * i + 48])
                triangles.append([list(values[3:6]), list(values[6:9]), list(values[9:12])])
            return triangles
    # ASCII STL.
    triangles, current = [], []
    for line in data.decode("ascii", errors="strict").splitlines():
        words = line.split()
        if words and words[0] == "vertex":
            current.append([float(w) for w in words[1:4]])
            if len(current) == 3:
                triangles.append(current)
                current = []
    if not triangles:
        sys.exit(f"{path}: no triangles read")
    return triangles


def normal(a, b, c):
    u = [b[i] - a[i] for i in range(3)]
    v = [c[i] - a[i] for i in range(3)]
    n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]]
    length = sum(x * x for x in n) ** 0.5
    return [x / length for x in n] if length > 0 else [0.0, 0.0, 0.0]


def write_stl(path, triangles, header):
    out = bytearray(header.encode("ascii")[:80].ljust(80, b" "))
    out += struct.pack("<I", len(triangles))
    for a, b, c in triangles:
        out += struct.pack("<12fH", *normal(a, b, c), *a, *b, *c, 0)
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    Path(path).write_bytes(bytes(out))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("input")
    parser.add_argument("output")
    parser.add_argument("--axis", choices=AXES, default="z")
    parser.add_argument("--cut-mm", type=float, required=True, help="cut plane")
    parser.add_argument("--extension-mm", type=float, required=True)
    parser.add_argument("--scale", type=float, default=1.0, help="metres per mesh unit")
    args = parser.parse_args()

    axis = AXES[args.axis]
    cut = args.cut_mm / 1000.0 / args.scale
    shift = args.extension_mm / 1000.0 / args.scale
    clearance = 0.0005 / args.scale

    triangles = read_stl(args.input)
    near = [v[axis] for t in triangles for v in t if abs(v[axis] - cut) < clearance]
    if near:
        sys.exit(
            f"{args.input}: {len(near)} vertices within 0.5 mm of the cut at {args.cut_mm} mm "
            f"on {args.axis}; choose a cut in a vertex-free band"
        )
    moved = 0
    for t in triangles:
        for v in t:
            if v[axis] >= cut:
                v[axis] += shift
                moved += 1
    if moved == 0:
        sys.exit(f"{args.input}: no vertex past the cut; nothing would stretch")
    write_stl(
        args.output,
        triangles,
        f"{Path(args.input).name} stretched {args.extension_mm:g} mm on {args.axis}",
    )


if __name__ == "__main__":
    main()
