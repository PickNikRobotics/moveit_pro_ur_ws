"""Build the pedestal's visual mesh as real Vention/8020 extrusion geometry.

The stand was one crude 96-vertex box wearing a picture of extrusion. That could never work:
a T-slot is a silhouette and a self-shadowing feature, so it has to exist in the geometry --
a map of one flattens out the moment the member is seen edge-on or lit from the side, and
under a box unwrap the fluting crosses half the faces anyway.

So the slots are modelled. The profile is Vention's 45 mm square with a T-slot centred on
each of its four faces, swept along every member, and the frame is assembled from those
members the way the real stand is: two base rails and a cross rail on castors, four column
beams raked inward, gusset plates at the junction, and a mounting plate on top.

Constraints this has to respect, all measured from what it replaces:

    - The column is the profile repeated on a 4 x 4 grid, packed edge to edge, so it is 180 mm
      square. It stops one profile short of the plate, and a single horizontal course of the
      same profile spans that gap, as the reference photographs show.
    - The envelope is 0.685 x 0.675 x 0.805 m and the mounting face is at z = 0, because the
      robot's base body sits there. Overrun the envelope and the stand grows through the
      floor at z = -0.812.
    - Visual only. The collision geom keeps `ur_stand.stl`, so nothing here changes physics,
      and the visual geom is already `contype="0" density="0"`.
    - UVs run around the profile perimeter in U and along the member in V, both in metres, so
      any surface detail follows the extrusion axis on every member rather than whichever
      world axis a box projection happened to pick.

Run from anywhere; writes next to this script:
    python3 generate_ur_stand_mesh.py
"""

from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
OUT = HERE / "ur_stand_visual.obj"

PROFILE = 0.045          # Vention modular profile, 45 mm square
SLOT_W = 0.014           # slot opening between the chamfer lips
SLOT_D = 0.009           # how deep the visible channel runs
CHAMFER = 0.003
FLOOR_Z = -0.812
TOP_Z = 0.0              # the robot mounts here
ENVELOPE = (0.685, 0.675, 0.805)

PLATE_HALF = 0.125
PLATE_T = 0.020

CASTER_R = 0.026
CASTER_TOP = -0.760
RAIL_Z = CASTER_TOP + PROFILE / 2.0
RAIL_HALF_X = 0.3425 - 0.001
RAIL_Y = 0.315          # so the footprint matches the envelope it replaces
CROSS_HALF_Y = RAIL_Y
COLUMN_BOTTOM = CASTER_TOP + PROFILE
CAP_Z = TOP_Z - PLATE_T - PROFILE / 2.0   # centre of the horizontal course under the plate
CAP_HALF_LEN = PLATE_HALF                 # the course runs the full width of the plate
COLUMN_TOP = TOP_Z - PLATE_T - PROFILE    # verticals stop short to make room for it
COLUMN_GRID = 4                 # 4 x 4 bars of the same profile, packed edge to edge
COLUMN_HALF = COLUMN_GRID * PROFILE / 2.0


def slot_profile() -> np.ndarray:
    """The 45 mm cross-section, as a closed polygon in the member's local XY plane.

    Walks the four sides in order. Each side runs corner -> land -> chamfer in -> slot floor
    -> chamfer out -> land -> next corner, so the slot is a real notch rather than a shaded
    band. The polygon stays convex-ish enough for a simple fan cap.
    """
    h = PROFILE / 2.0
    sw = SLOT_W / 2.0
    inner = h - SLOT_D
    lip = sw + CHAMFER
    side = [
        (h, -h), (h, -lip), (inner, -sw), (inner, sw), (h, lip), (h, h),
    ]
    pts = []
    for k in range(4):
        c, s = np.cos(k * np.pi / 2), np.sin(k * np.pi / 2)
        for (a, b) in side:
            pts.append((a * c - b * s, a * s + b * c))
    return np.array(pts, dtype=float)


PROFILE_PTS = slot_profile()
PERIM = np.concatenate([[0.0], np.cumsum(np.linalg.norm(
    np.diff(np.vstack([PROFILE_PTS, PROFILE_PTS[:1]]), axis=0), axis=1))])


class Mesh:
    def __init__(self) -> None:
        self.v: list = []
        self.vt: list = []
        self.f: list = []

    def add_quad(self, p, uv) -> None:
        base = len(self.v) + 1
        self.v.extend(p)
        self.vt.extend(uv)
        self.f.append((base, base + 1, base + 2, base + 3))

    def member(self, start, end, up=(0.0, 0.0, 1.0)) -> None:
        """Sweep the profile from `start` to `end`, with UVs in metres."""
        start, end = np.array(start, float), np.array(end, float)
        axis = end - start
        length = float(np.linalg.norm(axis))
        axis = axis / length
        ref = np.array(up, float)
        if abs(float(np.dot(ref, axis))) > 0.95:
            ref = np.array([1.0, 0.0, 0.0])
        ex = np.cross(ref, axis)
        ex /= np.linalg.norm(ex)
        ey = np.cross(axis, ex)
        n = len(PROFILE_PTS)
        for i in range(n):
            a, b = PROFILE_PTS[i], PROFILE_PTS[(i + 1) % n]
            pa = ex * a[0] + ey * a[1]
            pb = ex * b[0] + ey * b[1]
            self.add_quad(
                [start + pa, start + pb, end + pb, end + pa],
                [(PERIM[i], 0.0), (PERIM[i + 1], 0.0),
                 (PERIM[i + 1], length), (PERIM[i], length)],
            )
        # Flat caps, so a member seen end-on is closed rather than hollow.
        for at, rev in ((start, False), (end, True)):
            ring = [at + ex * p[0] + ey * p[1] for p in PROFILE_PTS]
            c = at
            for i in range(n):
                j = (i + 1) % n
                tri = [c, ring[j], ring[i]] if rev else [c, ring[i], ring[j]]
                base = len(self.v) + 1
                self.v.extend(tri)
                self.vt.extend([(0.0, 0.0), (PERIM[i], 0.0), (PERIM[j], 0.0)])
                self.f.append((base, base + 1, base + 2))

    def box(self, centre, half) -> None:
        cx, cy, cz = centre
        hx, hy, hz = half
        c = [(cx + sx * hx, cy + sy * hy, cz + sz * hz)
             for sx, sy, sz in [(-1, -1, -1), (1, -1, -1), (1, 1, -1), (-1, 1, -1),
                                (-1, -1, 1), (1, -1, 1), (1, 1, 1), (-1, 1, 1)]]
        quads = [(0, 1, 2, 3), (7, 6, 5, 4), (0, 4, 5, 1),
                 (1, 5, 6, 2), (2, 6, 7, 3), (3, 7, 4, 0)]
        for q in quads:
            self.add_quad([c[i] for i in q],
                          [(0.0, 0.0), (2 * hx, 0.0), (2 * hx, 2 * hy), (0.0, 2 * hy)])

    def cylinder(self, centre, r, h, seg=20) -> None:
        cx, cy, cz = centre
        for i in range(seg):
            a0 = 2 * np.pi * i / seg
            a1 = 2 * np.pi * (i + 1) / seg
            p0 = (cx + r * np.cos(a0), cy + r * np.sin(a0))
            p1 = (cx + r * np.cos(a1), cy + r * np.sin(a1))
            self.add_quad(
                [(p0[0], p0[1], cz - h / 2), (p1[0], p1[1], cz - h / 2),
                 (p1[0], p1[1], cz + h / 2), (p0[0], p0[1], cz + h / 2)],
                [(r * a0, 0.0), (r * a1, 0.0), (r * a1, h), (r * a0, h)])
            for zz, rev in ((cz - h / 2, True), (cz + h / 2, False)):
                tri = [(cx, cy, zz), (p0[0], p0[1], zz), (p1[0], p1[1], zz)]
                if rev:
                    tri = [tri[0], tri[2], tri[1]]
                base = len(self.v) + 1
                self.v.extend(tri)
                self.vt.extend([(0.0, 0.0), (r * a0, 0.0), (r * a1, 0.0)])
                self.f.append((base, base + 1, base + 2))

    def write(self, path: Path) -> None:
        with open(path, "w") as fh:
            fh.write("# Vention-style 8020 pedestal, generated by generate_ur_stand_mesh.py\n")
            for x, y, z in self.v:
                fh.write(f"v {x:.6f} {y:.6f} {z:.6f}\n")
            for u, w in self.vt:
                fh.write(f"vt {u:.6f} {w:.6f}\n")
            for face in self.f:
                fh.write("f " + " ".join(f"{i}/{i}" for i in face) + "\n")


def main() -> None:
    m = Mesh()

    # Castors, then the two base rails they carry, then the cross rail between them.
    for sx in (-1, 1):
        for sy in (-1, 1):
            m.cylinder((sx * (RAIL_HALF_X - 0.045), sy * RAIL_Y, (FLOOR_Z + CASTER_TOP) / 2.0),
                       CASTER_R, CASTER_TOP - FLOOR_Z)
    for sy in (-1, 1):
        m.member((-RAIL_HALF_X, sy * RAIL_Y, RAIL_Z), (RAIL_HALF_X, sy * RAIL_Y, RAIL_Z))
    m.member((0.0, -CROSS_HALF_Y, RAIL_Z), (0.0, CROSS_HALF_Y, RAIL_Z))

    # The column is the same profile repeated: a 4 x 4 block of vertical bars packed edge to
    # edge, running straight up to the underside of the mounting plate. Raking a few beams
    # inward only approximated the silhouette; repeating the real member is what the frame
    # actually is.
    offs = [(i - (COLUMN_GRID - 1) / 2.0) * PROFILE for i in range(COLUMN_GRID)]
    for ox in offs:
        for oy in offs:
            m.member((ox, oy, COLUMN_BOTTOM), (ox, oy, COLUMN_TOP))

    # A single horizontal course caps the verticals, which is how the real stand carries the
    # load out to the mounting plate: the column ends, a layer of the same profile runs across
    # it, and the plate sits on that. The verticals are shortened by exactly one profile so the
    # total height is unchanged. The course runs the full width of the plate rather than the
    # column, so it reaches the plate's edges.
    for oy in offs:
        m.member((-CAP_HALF_LEN, oy, CAP_Z), (CAP_HALF_LEN, oy, CAP_Z))

    # Gusset plates at the base of the column, and the mounting plate on top.
    for sx in (-1, 1):
        m.box((sx * (COLUMN_HALF + 0.004), 0.0, COLUMN_BOTTOM + 0.075),
              (0.005, COLUMN_HALF, 0.075))
    for sy in (-1, 1):
        m.box((0.0, sy * (COLUMN_HALF + 0.004), COLUMN_BOTTOM + 0.075),
              (COLUMN_HALF, 0.005, 0.075))
    m.box((0.0, 0.0, TOP_Z - PLATE_T / 2.0), (PLATE_HALF, PLATE_HALF, PLATE_T / 2.0))

    # Cap-screw heads around the mounting plate.
    # Counterbored, so the heads finish flush with the mounting face rather than standing
    # proud of it -- anything above z = 0 would push into the robot's base.
    for sx in (-1, 1):
        for sy in (-1, 1):
            m.cylinder((sx * (PLATE_HALF - 0.018), sy * (PLATE_HALF - 0.018), TOP_Z - 0.003),
                       0.006, 0.006, seg=10)

    m.write(OUT)
    v = np.array(m.v)
    lo, hi = v.min(0), v.max(0)
    print(f"wrote {OUT.name}: {len(m.v)} verts, {len(m.f)} faces")
    print(f"  bounds min {lo.round(4)}  max {hi.round(4)}")
    print(f"  size {(hi - lo).round(4)}  (envelope {ENVELOPE}, floor {FLOOR_Z}, mount {TOP_Z})")
    assert hi[2] <= TOP_Z + 1e-6, "mesh rises above the mounting face"
    assert lo[2] >= FLOOR_Z - 1e-6, "mesh goes through the floor"


if __name__ == "__main__":
    main()
