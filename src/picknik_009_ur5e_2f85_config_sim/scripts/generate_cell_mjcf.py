#!/usr/bin/env python3
"""Generate the 2F-85 cell MuJoCo fragments from the calibration files.

Usage: generate_cell_mjcf.py <cell_calibration.yaml> <board_offsets.yaml> <output_dir>

Writes three files into <output_dir>:
  cell_scene.xml    shelving and racks, the bin and its two paper bags on the steel cart, the
                    stand-corner pole and camera plate, the scene D415, the products on the racks
  wrist_orbbec.xml  the wrist Orbbec Gemini 305 at the calibrated wrist_orbbec_mount
  keyframes.xml     the "default" keyframe: the arm's start pose, the gripper open, the products;
                    gap_<N>mm keyframes with the middle rack's columns packed closer; and, for
                    each, <layout>_<product>_row<N> with that column's front units parked

The placement repeats the 2F-85 Load Calibrated Scene, Calibrated Bag and Add Calibrated Paper Bag
(picknik_009_ur5e_2f85_hw_config/objectives) and Place Shelving From Wall Board
(picknik_009_ur5e_config/objectives), so the MuJoCo bodies sit where the planning scene puts them.
Keep them in step. See design_docs/sim_2f85.md.
"""

import math
import sys
from pathlib import Path

import yaml

IDENTITY_XYZW = (0.0, 0.0, 0.0, 1.0)
# The racks' half-turn about world z, as TransformPose applies it in the placement subtree.
HALF_TURN_XYZW = (0.0, 0.0, 1.0, 0.0)
# floor_body in mjcf/assets/robot_description.xml: the robot stand's lowest point.
FLOOR_Z = -0.8120632171630859

# Calibrated Bag: the fingertip-to-corner contact offset, the corner-to-centre offset, and the
# bin and paper bag dimensions. Load Calibrated Scene: the bin wall thickness.
FINGERTIP_TO_CORNER = (-0.025259, -0.0008, 0.047015)
CORNER_TO_BIN_CENTRE = (-0.2286, -0.1651, -0.1397)
BIN_LENGTH, BIN_WIDTH, BIN_HEIGHT, BIN_WALL = 0.4445, 0.3175, 0.2794, 0.00635
PAPER_BAG_WIDTH, PAPER_BAG_HEIGHT, PAPER_WALL = 0.17, 0.365, 0.002

# Load Calibrated Scene: the stand-corner pole and the camera plate on it (fixed, not calibrated).
POLE_POS, POLE_SIZE = (0.269, -0.3545, -0.265), (0.04, 0.04, 1.08)
PLATE_POS, PLATE_XYZW = (0.338, -0.331325, 0.252775), (0.0, 0.0, -0.7071068, 0.7071068)
PLATE_SIZE = (0.00635, 0.1778, 0.04445)
SHELF_BACK_SIZE, SHELF_BASE_SIZE = (1.27, 0.08, 1.8288), (1.27, 0.48, 0.20)

# The cart under the bin (sim only: the planning scene keeps the larger table box, so it stays
# conservative). Its top is a little larger than the bin and stops short of the stand-corner pole.
CART_TOP_HALF = (0.30, 0.185, 0.012)
CART_LOWER_SHELF_Z = 0.22  # above the floor
CASTOR_RADIUS = 0.04
CART_LEG_RADIUS = 0.0125
CART_LEG_INSET = 0.025

# Visual-only copies of the shelving unit either side, as in the EPick sim.
DECOR_OFFSETS = {"left_2": -2.64, "left_1": -1.32, "right_1": 1.32, "right_2": 2.64}

# The arm's start pose, the same as urdf/ur_mujoco_ros2_control.xacro's initial_value entries.
ARM_HOME = (-1.7247421537211254, -1.634448340833275, 1.3683251489074058,
            -1.6557413036074322, -1.5335255945699477, -0.1013943676741379)
# The 2F-85 hinge joints in mjcf/assets/robot_description.xml, all zero (open).
GRIPPER_JOINTS = 8

# The products standing on the racks, pickable: (rack, product, offset along the rack in world x
# from the rack centre). The middle rack holds one of each shopping-list product, in the real
# cell's order from world -x (soup) to +x (pudding); its offsets only order them, the layouts
# below place them (DEFAULT_GAP_MM apart in default). Two boxes on the top rack.
LAYOUT = (
    ("middle", "pudding_box", 0.2),
    ("middle", "gelatin_box", 0.1),
    ("middle", "mustard_bottle", 0.0),
    ("middle", "pringles_can", -0.1),
    ("middle", "tomato_soup_can", -0.2),
    ("top", "cracker_box", 0.15),
    ("top", "sugar_box", -0.15),
)
# The default layout's edge-to-edge gap between middle-rack products: 2 in.
DEFAULT_GAP_MM = 50.8
# Product centres stand this far behind the rack's reference point (world +y, into the shelf).
PRODUCT_SETBACK = 0.08
# Dropped onto the rack from this height, so no start pose interpenetrates it.
PRODUCT_DROP = 0.002
# Middle-rack columns: this many of each product, one behind another, ROW_GAP apart front to back.
COLUMN_DEPTH = 1
ROW_GAP = 0.01
# Each middle-rack product's collision extent along world y (into the shelf) from its body origin,
# standing as placed (min, max), measured with MuJoCo like rest_z. Rows are spaced by it.
SHELF_Y_EXTENT = {
    "mustard_bottle": (-0.0294, 0.0287),
    "tomato_soup_can": (-0.0342, 0.0343),
    "pudding_box": (-0.0190, 0.0200),
    "gelatin_box": (-0.0150, 0.0150),
    "pringles_can": (-0.04, 0.04),
}
# <layout>_<product>_row<N> keyframes park the units in front of row N here, on the floor behind
# the robot and out of both cameras' views, so row N is the front of its column: a second (or
# third) pick from a column, from one reset. Spaced PARK_PITCH apart along world x.
PARK_XY = (-1.2, -2.5)
PARK_PITCH = 0.3
# Keyframe names use the catalog's short names, the Objectives' target_product values.
CATALOG_NAME = {
    "mustard_bottle": "mustard", "tomato_soup_can": "soup", "pudding_box": "pudding",
    "gelatin_box": "jello", "cracker_box": "crackers", "sugar_box": "sugar", "pringles_can": "pringles",
}

# Close-spacing keyframes, gap_<N>mm: the same products, with the middle rack's packed this many
# millimetres apart edge to edge and centred on the rack (the default layout leaves about 70 mm).
# For trying picks between close neighbours, with longer finger tips or without: see
# design_docs/robotiq_2f85_finger_extensions.md.
SPACING_GAPS_MM = (50, 40, 30, 20, 10)
# Each middle-rack product's collision extent along world x from its body origin, standing as
# placed (min, max), measured with MuJoCo like rest_z. The gap is between these.
SHELF_X_EXTENT = {
    "mustard_bottle": (-0.0305, 0.0313),  # the catalog-width meshes (product_assets.xml)
    "tomato_soup_can": (-0.0336, 0.0347),
    "pudding_box": (-0.0353, 0.0347),  # narrowed to the catalog's 70 mm (product_assets.xml)
    "gelatin_box": (-0.0360, 0.0360),
    "pringles_can": (-0.04, 0.04),
}

# Geoms, inertia and label-forward euler of each product, from the EPick sim's
# mjcf/assets/extra_objects.xml bodies (the mustard from the YCB model). rest_z is the body
# origin's height above the surface it stands on in that orientation, measured from the
# collision geometry with MuJoCo.
PRODUCTS = {'tomato_soup_can': {'geoms': [{'type': 'mesh',
                                'mesh': 'tomato_soup_can_visual_mesh',
                                'material': 'tomato_soup_can_material',
                                'contype': '0',
                                'conaffinity': '0',
                                'group': '2'},
                               {'type': 'mesh',
                                'mesh': 'tomato_soup_can_collision_mesh_0',
                                'contype': '1',
                                'conaffinity': '1',
                                'group': '3'},
                               {'type': 'mesh',
                                'mesh': 'tomato_soup_can_collision_mesh_1',
                                'contype': '1',
                                'conaffinity': '1',
                                'group': '3'},
                               {'type': 'mesh',
                                'mesh': 'tomato_soup_can_collision_mesh_2',
                                'contype': '1',
                                'conaffinity': '1',
                                'group': '3'},
                               {'type': 'mesh',
                                'mesh': 'tomato_soup_can_collision_mesh_3',
                                'contype': '1',
                                'conaffinity': '1',
                                'group': '3'},
                               {'type': 'mesh',
                                'mesh': 'tomato_soup_can_collision_mesh_4',
                                'contype': '1',
                                'conaffinity': '1',
                                'group': '3'}],
                     'inertial': {'pos': '0 0 0',
                                  'mass': '0.3',
                                  'diaginertia': '0.001 0.001 0.001'},
                     'euler': '0 0 -1.5708',
                     'rest_z': 0.05027,
                     'height': 0.1025},
 'pudding_box': {'geoms': [{'type': 'mesh',
                            'mesh': 'pudding_box_catalog_visual_mesh',
                            'material': 'pudding_box_material',
                            'contype': '0',
                            'conaffinity': '0',
                            'group': '2'},
                           {'type': 'box',
                            'size': '0.0445 0.035 0.0195',
                            'pos': '-0.0005 -0.0005 -0.0005',
                            'contype': '1',
                            'conaffinity': '1',
                            'group': '3'}],
                 'inertial': {'pos': '0 0 0',
                              'mass': '0.187',
                              'diaginertia': '0.000222686 0.000147138 0.000322419'},
                 'euler': '1.5708 0 -1.5708',
                 'rest_z': 0.044,
                 'height': 0.089},
 'gelatin_box': {'geoms': [{'type': 'mesh',
                            'mesh': 'gelatin_box_visual_mesh',
                            'material': 'gelatin_box_material',
                            'contype': '0',
                            'conaffinity': '0',
                            'group': '2'},
                           {'type': 'box',
                            'size': '0.036 0.0445 0.015',
                            'pos': '0 -0.0005 0',
                            'contype': '1',
                            'conaffinity': '1',
                            'group': '3'}],
                 'inertial': {'pos': '0 0 0',
                              'mass': '0.097',
                              'diaginertia': '0.0000713030 0.0000491790 0.000105932'},
                 'euler': '1.5708 0 3.1416',
                 'rest_z': 0.044,
                 'height': 0.089},
 'cracker_box': {'geoms': [{'type': 'mesh',
                            'mesh': 'cracker_box_visual_mesh',
                            'material': 'cracker_box_material',
                            'contype': '0',
                            'conaffinity': '0',
                            'group': '2'},
                           {'type': 'box',
                            'size': '0.036 0.082 0.107',
                            'pos': '0.001 0 0.001',
                            'contype': '1',
                            'conaffinity': '1',
                            'group': '3'}],
                 'inertial': {'pos': '0 0 0',
                              'mass': '0.411',
                              'diaginertia': '0.00248970 0.00174607 0.00109874'},
                 'euler': '0 0 -1.5708',
                 'rest_z': 0.106,
                 'height': 0.214},
 'sugar_box': {'geoms': [{'type': 'mesh',
                          'mesh': 'sugar_box_visual_mesh',
                          'material': 'sugar_box_material',
                          'contype': '0',
                          'conaffinity': '0',
                          'group': '2'},
                         {'type': 'box',
                          'size': '0.0225 0.0465 0.088',
                          'pos': '0.0005 0.0005 0.002',
                          'contype': '1',
                          'conaffinity': '1',
                          'group': '3'}],
               'inertial': {'pos': '0 0 0',
                            'mass': '0.514',
                            'diaginertia': '0.00169722 0.00141361 0.000457204'},
               'euler': '0 0 -1.5708',
               'rest_z': 0.086,
               'height': 0.176},
 'mustard_bottle': {'geoms': [{'type': 'mesh',
                               'mesh': 'mustard_bottle_catalog_visual_mesh',
                               'material': 'mustard_bottle_material',
                               'contype': '0',
                               'conaffinity': '0',
                               'group': '2'},
                              {'type': 'mesh',
                               'mesh': 'mustard_bottle_catalog_collision_mesh_0',
                               'contype': '1',
                               'conaffinity': '1',
                               'group': '3'},
                              {'type': 'mesh',
                               'mesh': 'mustard_bottle_catalog_collision_mesh_1',
                               'contype': '1',
                               'conaffinity': '1',
                               'group': '3'},
                              {'type': 'mesh',
                               'mesh': 'mustard_bottle_catalog_collision_mesh_2',
                               'contype': '1',
                               'conaffinity': '1',
                               'group': '3'}],
                    'inertial': {'pos': '0 0 0',
                                 'mass': '0.603',
                                 'diaginertia': '0.001 0.001 0.001'},
                    'euler': '0 0 -1.5708',
                    'rest_z': 0.07848,
                    'height': 0.1917},
 # The Pringles tube (product_assets.xml): 0.08 m across and 0.23 m tall, centred on its origin,
 # colliding as a cylinder. The yaw turns its label (local -x) to world -y.
 'pringles_can': {'geoms': [{'type': 'mesh',
                             'mesh': 'pringles_visual_mesh',
                             'material': 'pringles_material',
                             'contype': '0',
                             'conaffinity': '0',
                             'group': '2'},
                            {'type': 'cylinder',
                             'size': '0.04 0.115',
                             'contype': '1',
                             'conaffinity': '1',
                             'group': '3'}],
                  'inertial': {'pos': '0 0 0',
                               'mass': '0.18',
                               'diaginertia': '0.00087 0.00087 0.000144'},
                  'euler': '0 0 1.5708',
                  'rest_z': 0.115,
                  'height': 0.23}}


def rotate(q_xyzw, v):
    """Rotate vector v by the unit quaternion q (x, y, z, w)."""
    x, y, z, w = q_xyzw
    n = (x * x + y * y + z * z + w * w) ** 0.5
    x, y, z, w = x / n, y / n, z / n, w / n
    cx, cy, cz = y * v[2] - z * v[1], z * v[0] - x * v[2], x * v[1] - y * v[0]
    ccx, ccy, ccz = y * cz - z * cy, z * cx - x * cz, x * cy - y * cx
    return [v[0] + 2 * (w * cx + ccx), v[1] + 2 * (w * cy + ccy), v[2] + 2 * (w * cz + ccz)]


def add(a, b):
    return [a[i] + b[i] for i in range(3)]


def quat_mul(a, b):
    """Hamilton product of two (w, x, y, z) quaternions."""
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw)


def euler_xyz_to_wxyz(euler):
    """MuJoCo's default eulerseq "xyz": intrinsic, R = Rx(a) Ry(b) Rz(c)."""
    a, b, c = (float(v) for v in euler.split())
    qx = (math.cos(a / 2), math.sin(a / 2), 0.0, 0.0)
    qy = (math.cos(b / 2), 0.0, math.sin(b / 2), 0.0)
    qz = (math.cos(c / 2), 0.0, 0.0, math.sin(c / 2))
    return quat_mul(quat_mul(qx, qy), qz)


def section_pose(calibration, name, frame="world"):
    try:
        pose = calibration[name]["pose"]
        got = calibration[name]["header"]["frame_id"]
    except (KeyError, TypeError) as error:
        sys.exit(f"cell_calibration.yaml: section '{name}' is missing or incomplete ({error})")
    if got != frame:
        sys.exit(f"cell_calibration.yaml: section '{name}' is in frame '{got}', expected '{frame}'")
    return [float(pose["position"][k]) for k in "xyz"], tuple(float(pose["orientation"][k]) for k in "xyzw")


def offset(offsets, name):
    try:
        values = [float(v) for v in str(offsets[name]["xyz"]).split(";")]
    except (KeyError, TypeError, ValueError) as error:
        sys.exit(f"board_offsets.yaml: section '{name}' is missing or malformed ({error})")
    if len(values) != 3:
        sys.exit(f"board_offsets.yaml: section '{name}' needs three values 'x;y;z'")
    return values


def f(*values):
    return " ".join(f"{v:.6f}" for v in values)


def wxyz(q_xyzw):
    x, y, z, w = q_xyzw
    return f(w, x, y, z)


def box(name, half, pos=(0, 0, 0), material=None, visual_only=False, quat=None, group=2):
    attrs = [f'name="{name}"', 'type="box"', f'size="{f(*half)}"', f'pos="{f(*pos)}"']
    if quat:
        attrs.append(f'quat="{quat}"')
    if material:
        attrs.append(f'material="{material}"')
    if visual_only:
        attrs.append('contype="0" conaffinity="0"')
    attrs.append(f'group="{group}"')
    return "<geom " + " ".join(attrs) + " />"


def cylinder(name, radius, half_length, pos, material, euler=None, visual_only=False):
    attrs = [f'name="{name}"', 'type="cylinder"', f'size="{f(radius, half_length)}"', f'pos="{f(*pos)}"']
    if euler:
        attrs.append(f'euler="{euler}"')
    attrs.append(f'material="{material}"')
    if visual_only:
        attrs.append('contype="0" conaffinity="0"')
    attrs.append('group="2"')
    return "<geom " + " ".join(attrs) + " />"


def half(size):
    return [s / 2.0 for s in size]


def rack(name, pose, visual_only):
    p, q = pose
    geoms = [f'<geom name="{name}_visual" type="mesh" mesh="chunky_shelf_mesh" material="shelf_surface_material" '
             'contype="0" conaffinity="0" group="2" />']
    if not visual_only:
        geoms.append(f'<geom name="{name}_collision" type="mesh" mesh="chunky_shelf_mesh" group="3" />')
    return f'<body name="{name}" pos="{f(*p)}" quat="{wxyz(q)}">' + "".join(geoms) + "</body>"


def shelving_unit(suffix, poses, visual_only):
    s = f"_{suffix}" if suffix else ""
    back_p, base_p = poses["shelf_back"][0], poses["shelf_base"][0]
    parts = [
        f'<body name="shelf_back{s}" pos="{f(*back_p)}">'
        + box(f"shelf_back{s}_geom", half(SHELF_BACK_SIZE), material="shelf_pegboard_material",
              visual_only=visual_only) + "</body>",
        f'<body name="shelf_base{s}" pos="{f(*base_p)}">'
        + box(f"shelf_base{s}_geom", half(SHELF_BASE_SIZE), material="shelf_metal_material",
              visual_only=visual_only) + "</body>",
    ]
    for level in ("top", "middle", "bottom"):
        parts.append(rack(f"calibrated_{level}_shelf{s}", poses[f"{level}_shelf"], visual_only))
    return "\n    ".join(parts)


def bin_and_bags(centre):
    t, pt = BIN_WALL, PAPER_WALL
    L, W, H = BIN_LENGTH, BIN_WIDTH, BIN_HEIGHT
    ox, oy = L / 2 + t / 2, W / 2 + t / 2
    geoms = [
        box("calibrated_bin_wall_px", (t / 2, W / 2, H / 2), (ox, 0, 0), "tote_material"),
        box("calibrated_bin_wall_nx", (t / 2, W / 2, H / 2), (-ox, 0, 0), "tote_material"),
        box("calibrated_bin_wall_py", (L / 2 + t, t / 2, H / 2), (0, oy, 0), "tote_material"),
        box("calibrated_bin_wall_ny", (L / 2 + t, t / 2, H / 2), (0, -oy, 0), "tote_material"),
        # The real bin's floor. The planning scene has none (the table is its floor); here the
        # floor's top face is the calibrated floor height and the cart sits under it.
        box("calibrated_bin_floor", (L / 2 + t, W / 2 + t, t / 2), (0, 0, -H / 2 - t / 2), "tote_material"),
    ]
    # Add Calibrated Paper Bag, with every wall the paper's thickness: the planning scene's
    # thicker robot-side wall is a planner margin, not paper.
    cx = L / 2 - PAPER_BAG_WIDTH / 2
    hx, hy = PAPER_BAG_WIDTH / 2 - pt / 2, W / 2 - pt / 2
    cz = PAPER_BAG_HEIGHT / 2 - H / 2
    for side, sign in (("px", 1.0), ("nx", -1.0)):
        bx = sign * cx
        n = f"paper_bag_{side}"
        geoms += [
            box(f"{n}_wall_px", (pt / 2, W / 2, PAPER_BAG_HEIGHT / 2), (bx + hx, 0, cz), "paper_bag_material"),
            box(f"{n}_wall_nx", (pt / 2, W / 2, PAPER_BAG_HEIGHT / 2), (bx - hx, 0, cz), "paper_bag_material"),
            box(f"{n}_wall_py", (PAPER_BAG_WIDTH / 2, pt / 2, PAPER_BAG_HEIGHT / 2), (bx, hy, cz), "paper_bag_material"),
            box(f"{n}_wall_ny", (PAPER_BAG_WIDTH / 2, pt / 2, PAPER_BAG_HEIGHT / 2), (bx, -hy, cz), "paper_bag_material"),
            box(f"{n}_floor", (PAPER_BAG_WIDTH / 2 - pt, W / 2 - pt, pt / 2), (bx, 0, -H / 2 + pt / 2), "paper_bag_material"),
        ]
    return f'<body name="calibrated_bin" pos="{f(*centre)}">' + "".join(geoms) + "</body>"


def cart(bin_centre):
    """The steel utility cart the bin stands on: top shelf, lower shelf, four legs, castors."""
    top_z = bin_centre[2] - BIN_HEIGHT / 2 - BIN_WALL  # under the bin floor
    tx, ty, tz = CART_TOP_HALF
    top_c = top_z - tz
    lower_c = FLOOR_Z + CART_LOWER_SHELF_Z
    leg_bottom = FLOOR_Z + 2 * CASTOR_RADIUS
    leg_top = top_c - tz
    leg_half = (leg_top - leg_bottom) / 2
    geoms = [
        box("cart_top", CART_TOP_HALF, (0, 0, top_c - bin_centre[2]), "polished_steel"),
        box("cart_lower_shelf", CART_TOP_HALF, (0, 0, lower_c - bin_centre[2]), "polished_steel"),
    ]
    for i, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
        lx, ly = sx * (tx - CART_LEG_INSET), sy * (ty - CART_LEG_INSET)
        geoms.append(cylinder(f"cart_leg_{i}", CART_LEG_RADIUS, leg_half,
                              (lx, ly, leg_bottom + leg_half - bin_centre[2]), "polished_steel"))
        geoms.append(cylinder(f"cart_castor_{i}", CASTOR_RADIUS, 0.012,
                              (lx, ly, FLOOR_Z + CASTOR_RADIUS - bin_centre[2]), "castor_material",
                              euler="0 1.5708 0", visual_only=True))
    # The cart frame follows the bin in x and y only.
    return f'<body name="cart" pos="{f(bin_centre[0], bin_centre[1], bin_centre[2])}">' + "".join(geoms) + "</body>"


def product_body(name, spec, pos, quat_wxyz):
    inertial = "<inertial " + " ".join(f'{k}="{v}"' for k, v in spec["inertial"].items()) + " />"
    geoms = "".join(
        f'<geom name="{name}_geom_{i}" ' + " ".join(f'{k}="{v}"' for k, v in g.items()) + " />"
        for i, g in enumerate(spec["geoms"])
    )
    return (f'<body name="{name}" pos="{f(*pos)}" quat="{f(*quat_wxyz)}">'
            f'<freejoint name="{name}_joint" />{inertial}{geoms}</body>')


def main():
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    calibration_path, offsets_path, out_dir = sys.argv[1:]
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    calibration = yaml.safe_load(Path(calibration_path).read_text())
    offsets = yaml.safe_load(Path(offsets_path).read_text())

    # Shelving: Place Shelving From Wall Board.
    board_p, board_q = section_pose(calibration, "wall_board")
    corner = add(board_p, rotate(board_q, offset(offsets, "wall_corner_in_wall_board")))
    poses = {
        "shelf_back": (add(corner, offset(offsets, "wall_center_from_wall_corner")), IDENTITY_XYZW),
        "shelf_base": (add(corner, offset(offsets, "shelf_base_from_wall_corner")), IDENTITY_XYZW),
    }
    for level in ("top", "middle", "bottom"):
        poses[f"{level}_shelf"] = (add(corner, offset(offsets, f"{level}_rack_from_wall_corner")), HALF_TURN_XYZW)

    # The bin: Calibrated Bag, from the touched front-left corner, square to world.
    tip_p, tip_q = section_pose(calibration, "calibrated_bin_front_left_corner")
    bin_corner = add(tip_p, rotate(tip_q, FINGERTIP_TO_CORNER))
    bin_centre = add(bin_corner, CORNER_TO_BIN_CENTRE)

    camera_p, camera_q = section_pose(calibration, "scene_camera_link")
    mount_p, mount_q = section_pose(calibration, "wrist_orbbec_mount", frame="d415_mount_link")

    # Products, standing on their racks with their labels to the robot. Every unit is one body:
    # (LAYOUT index, row from the front). The keyframes move the same bodies.
    units = [(i, row) for i, (level, _, _) in enumerate(LAYOUT)
             for row in range(COLUMN_DEPTH if level == "middle" else 1)]

    def unit_pose(i, row, dx):
        level, product, _ = LAYOUT[i]
        spec = PRODUCTS[product]
        rack_p, rack_q = poses[f"{level}_shelf"]
        depth = SHELF_Y_EXTENT[product][1] - SHELF_Y_EXTENT[product][0] if row else 0.0
        y = rack_p[1] + PRODUCT_SETBACK + row * (depth + ROW_GAP)
        p = [rack_p[0] + dx, y, rack_p[2] + spec["rest_z"] + PRODUCT_DROP]
        return p, euler_xyz_to_wxyz(spec["euler"])

    def parked_pose(i, slot):
        spec = PRODUCTS[LAYOUT[i][1]]
        p = [PARK_XY[0] + slot * PARK_PITCH, PARK_XY[1], FLOOR_Z + spec["rest_z"] + PRODUCT_DROP]
        return p, euler_xyz_to_wxyz(spec["euler"])

    # The middle rack's column offsets along x: packed in LAYOUT order, centred on the rack,
    # DEFAULT_GAP_MM apart edge to edge in default and gap_<N>mm apart in the others.
    middle = sorted((i for i, (level, _, _) in enumerate(LAYOUT) if level == "middle"), key=lambda i: -LAYOUT[i][2])

    def packed(gap):
        widths = [SHELF_X_EXTENT[LAYOUT[i][1]][1] - SHELF_X_EXTENT[LAYOUT[i][1]][0] for i in middle]
        edge = (sum(widths) + gap * (len(middle) - 1)) / 2.0  # the +x edge of the row
        dxs = {}
        for i in middle:
            low, high = SHELF_X_EXTENT[LAYOUT[i][1]]
            dxs[i] = edge - high
            edge = dxs[i] + low - gap
        return dxs

    layouts = {"default": packed(DEFAULT_GAP_MM / 1000.0)}
    for gap_mm in SPACING_GAPS_MM:
        layouts[f"gap_{gap_mm}mm"] = packed(gap_mm / 1000.0)

    products = []
    counts = {}
    for i, row in units:
        product = LAYOUT[i][1]
        p, q = unit_pose(i, row, layouts["default"].get(i, LAYOUT[i][2]))
        counts[product] = counts.get(product, 0) + 1
        products.append(product_body(f"{product}_{counts[product]}", PRODUCTS[product], p, q))

    # Each layout full, and with the front unit(s) of one column parked.
    keyframe_qpos = {}
    for layout, dxs in layouts.items():
        variants = [(layout, None, 0)] + [
            (f"{layout}_{CATALOG_NAME[LAYOUT[i][1]]}_row{front + 1}", i, front)
            for i in middle for front in range(1, COLUMN_DEPTH)
        ]
        for name, column, front in variants:
            qpos, slot = [], 0
            for i, row in units:
                if i == column and row < front:
                    p, q = parked_pose(i, slot)
                    slot += 1
                else:
                    p, q = unit_pose(i, row, dxs.get(i, LAYOUT[i][2]))
                qpos += [*p, *q]
            keyframe_qpos[name] = qpos

    body = [
        "<!-- GENERATED by scripts/generate_cell_mjcf.py from cell_calibration.yaml and",
        "     board_offsets.yaml at package build time. Do not edit; see design_docs/sim_2f85.md. -->",
        shelving_unit("", poses, visual_only=False),
    ]
    for suffix, dx in DECOR_OFFSETS.items():
        body.append(f'<body name="shelving_row_{suffix}" pos="{f(dx, 0, 0)}">' + shelving_unit(suffix, poses, True) + "</body>")
    body += [
        # Decorative products on the flanking units, laid out for the EPick sim's back wall.
        f'<body name="shelved_products" pos="{f(*poses["shelf_back"][0])}">'
        '<body name="shelved_products_layout" pos="0.06 -0.9678 -0.1357">'
        '<include file="assets/shelved_products.xml" /></body></body>',
        bin_and_bags(bin_centre),
        cart(bin_centre),
        f'<body name="robot_stand_corner_pole" pos="{f(*POLE_POS)}">'
        + box("robot_stand_corner_pole_geom", half(POLE_SIZE), material="workcell_material") + "</body>",
        f'<body name="camera_pole_mount_plate" pos="{f(*PLATE_POS)}" quat="{wxyz(PLATE_XYZW)}">'
        + box("camera_pole_mount_plate_geom", half(PLATE_SIZE), material="pole_material") + "</body>",
        # The scene D415 at scene_camera_link; camera and optical site at the colour sensor, as in
        # the EPick sim.
        f'<body name="calibrated_camera" pos="{f(*camera_p)}" quat="{wxyz(camera_q)}">'
        + box("calibrated_camera_visual", (0.010025, 0.0495, 0.0115), (0, -0.02, 0), visual_only=True)
        + '<site name="scene_camera_optical_frame" pos="0 0.015 0" quat="0.5 -0.5 0.5 -0.5" />'
        # Every camera renders at the MJCF offscreen size (the wrist Orbbec's), which MujocoSystem
        # requires; fovy keeps the EPick sim's horizontal field of view at that aspect. Not the
        # real D415's colour stream (640x480); replace with a measured camera_info.
        + '<camera name="scene_camera" pos="0 0.015 0" fovy="49.59" mode="fixed" resolution="1280 800" '
        'quat="0.5 0.5 -0.5 -0.5" /></body>',
        *products,
    ]
    (out / "cell_scene.xml").write_text("<cell_scene>\n    " + "\n    ".join(body) + "\n</cell_scene>\n")

    (out / "wrist_orbbec.xml").write_text(
        "<wrist_orbbec>\n"
        "  <!-- GENERATED by scripts/generate_cell_mjcf.py from the wrist_orbbec_mount section of\n"
        "       cell_calibration.yaml. Camera-link axes: x out of the lens, y left, z up; the box is\n"
        "       the URDF's measured body. The camera's name gives its frame, wrist_orbbec_optical_frame. -->\n"
        f'  <body name="wrist_orbbec_sim_link" pos="{f(*mount_p)}" quat="{wxyz(mount_q)}">\n'
        '    <geom name="wrist_orbbec_visual" type="box" size="0.0115 0.021 0.023" pos="-0.0115 0 0" '
        'material="robotiq_85_black" contype="0" conaffinity="0" group="2" />\n'
        '    <geom name="wrist_orbbec_collision" type="box" size="0.0115 0.021 0.023" pos="-0.0115 0 0" group="3" />\n'
        '    <site name="wrist_orbbec_optical_frame" quat="0.5 -0.5 0.5 -0.5" />\n'
        # fovy is the vertical field of view of the real Gemini 305's colour camera_info at this
        # resolution (fy = 611.6 px at 800 rows), as saved by scripts/measure_product_profile.py
        # snap on 2026-11-17. MuJoCo and Nyx render it as a pinhole, without its distortion.
        '    <camera name="wrist_orbbec" mode="fixed" fovy="66.37" resolution="1280 800" quat="0.5 0.5 -0.5 -0.5" />\n'
        "  </body>\n</wrist_orbbec>\n"
    )

    robot_qpos = [*ARM_HOME, *([0.0] * GRIPPER_JOINTS)]
    ctrl = [*ARM_HOME, 0.0]
    keys = keyframe_qpos
    (out / "keyframes.xml").write_text(
        "<mujocoinclude>\n"
        "  <!-- GENERATED by scripts/generate_cell_mjcf.py. qpos: the six arm joints, the 2F-85's\n"
        f"       {GRIPPER_JOINTS} joints (open), then one free joint per product unit in LAYOUT order,\n"
        "       front row first. ctrl: the six arm actuators, then the gripper (open). gap_<N>mm: the\n"
        "       middle rack's columns <N> mm apart (SPACING_GAPS_MM); _<product>_row<N>: that column's\n"
        "       units in front of row N parked behind the robot. -->\n"
        "  <keyframe>\n"
        + "".join(f'    <key name="{name}" qpos="{f(*robot_qpos, *q)}" ctrl="{f(*ctrl)}" />\n' for name, q in keys.items())
        + "  </keyframe>\n</mujocoinclude>\n"
    )


if __name__ == "__main__":
    main()
