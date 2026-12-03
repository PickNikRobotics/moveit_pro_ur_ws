#!/usr/bin/env python3
"""Read a BT.CPP FileLogger2 .btlog and time every motion plan in it.

The objective server writes one .btlog per Objective run when its enable_bt_file_logging parameter
is on (the 2F-85 hardware config sets it through ros_global_params). On the host they are in
~/.ros/log_moveit_pro/bt_logs/. Standard library only; used by cycle_time_report.py.

File format (behaviortree_cpp/loggers/bt_file_logger_v2.h; BT.CPP 4.9, which Pro 10.2 ships, first
writes the magic "BTCPP4-FileLogger2" and a one-byte version, which that header does not mention):
  [18 bytes "BTCPP4-FileLogger2" + 1 version byte]
  4 bytes   little-endian int32: length N of the tree XML
  N bytes   the tree XML, every node carrying _uid and _fullPath
  8 bytes   little-endian int64: first timestamp, microseconds since the epoch
  then 9-byte records: 6-byte microsecond offset from that timestamp, 2-byte node uid,
  1-byte status (0 idle, 1 running, 2 success, 3 failure, 4 skipped)

A plan is one running -> success / failure interval of a planning node. Its step comes from the
node's _fullPath: the subtree instance and node names say what the plan is for. See
design_docs/cycle_time_monitor.md.
"""

import glob
import os
import re
import struct
import xml.etree.ElementTree as ET

KINDS = {
    "PlanMTCTask": "MTC task",
    "PlanCartesianPath": "Cartesian path",
    "PlanToJointGoal": "Joint-space plan (Pro RRT)",
    "ValidateTrajectory": "Collision check",
    "PlanApproachTrajectory": "Approach trajectory",
}
KIND_ORDER = ["MTC task", "Cartesian path", "Joint-space plan (Pro RRT)", "Collision check", "Approach trajectory"]
STATUS = {0: "idle", 1: "running", 2: "success", 3: "failure", 4: "skipped"}

# (path segment pattern, group, step). Matched from the end of _fullPath, first match wins.
_CARRY = re.compile(r"^(?P<upright>Upright)?Plan(?P<high>High)?Carry(?P<how>WithRetreat|WithShortRetreat|Direct)$")
_CARRY_HOW = {"WithRetreat": "with the straight retreat", "WithShortRetreat": "with a short retreat",
              "Direct": "without the retreat"}
STEPS = [
    (r"^MoveToUnshelveStart$", "Waypoint moves", "Move to the start view"),
    (r"^MoveToView$", "Waypoint moves", "Move to a view"),
    (r"^ReturnToPickView$", "Waypoint moves", "Return to the pick view"),
    (r"^ReturnToStartAfterFailure$", "Waypoint moves", "Return to start after a failed pick"),
    (r"^BackToStartWhenDone$", "Waypoint moves", "Back to start, shelf done"),
    (r"^PlanStraightFrontApproach$", "Approach", "Front grasp, straight in"),
    (r"^PlanLeanedFrontApproach$", "Approach", "Front grasp, leaned forward"),
    (r"^PlanTurnedFrontApproach$", "Approach", "Front grasp, turned"),
    (r"^TopFirstPlanTopApproach", "Approach", "Top grasp tried first"),
    (r"^PlanTopApproach$", "Approach", "Top grasp"),
    (r"^ApproachThenLiftOut$", "Extraction check", "Approach, then lift straight out"),
    (r"^ApproachThenBackOut$", "Extraction check", "Approach, then back out and lift"),
    (r"^PlanAlignedStraightIn$", "Pre-grasp re-alignment", "Corrected straight in"),
    (r"^ValidateAlignedStraightIn$", "Pre-grasp re-alignment", "Check the corrected straight in"),
    (r"^UprightPlanCarryDuringTheClose$", "Carry", "Upright, planned during the close"),
    (r"^PlanCarryDuringTheClose$", "Carry", "Gripper down, planned during the close"),
    (r"^Plan(Tall|Listed|LastDitch)?Carry(BackOut)?Retrace$|^PlanLastDitchRetrace$", "Carry", "Back-out retracing the approach"),
    (r"^Plan(Listed)?CarryBackOutShort$", "Carry", "Back-out, the usual retreat"),
    (r"^PlanTallCarryBackOutOfTheShelf$", "Carry", "Tall back-out, 35 cm"),
    (r"^PlanListedCarryBackOutFirst$", "Carry", "Listed back-out, 35 cm"),
    (r"^PlanLastDitchBackOut$", "Carry", "Last-ditch back-out without the neighbour boxes"),
    (r"^PlanCarryBackOutFirst$", "Carry", "After backing out first"),
    (r"^PlanCarryFromWhereTheOperatorLeftIt$", "Carry", "After teleop"),
    (r"^PlanSecondLegToTheBag$", "Carry", "Second leg, on to the bag"),
    (r"^PlanInOverTheBag$", "Gentle Bag", "In over the bag"),
    (r"^ValidateInOverTheBag$", "Gentle Bag", "Check in over the bag"),
    (r"^PlanDescentToContact$", "Gentle Bag", "Descent into the bag"),
    (r"^ValidateDescentAgainstBagWalls$", "Gentle Bag", "Check the descent against the bag walls"),
    (r"^PlanRetreatFromBag$", "Gentle Bag", "Retreat out of the bag"),
    (r"^LiftAndWeigh$", "Grasp check", "Weigh lift"),
    (r"^PutBackReleaseAndStop$", "Grasp check", "Put a missed product back"),
]
GROUP_ORDER = ["Waypoint moves", "Approach", "Extraction check", "Pre-grasp re-alignment", "Carry",
               "Gentle Bag", "Grasp check", "Other"]


def _segments(full_path):
    # BT.CPP may append "::<uid>" to a repeated name; strip it.
    return [s.split("::")[0] for s in (full_path or "").split("/") if s]


def step_of(full_path):
    """(group, step) for a planning node's _fullPath."""
    segs = _segments(full_path)
    for seg in reversed(segs):
        m = _CARRY.match(seg)
        if m:
            bits = ["upright" if m.group("upright") else "gripper down"]
            if m.group("high"):
                bits.append("to the high drop")
            return "Carry", f"{', '.join(bits).capitalize()}, {_CARRY_HOW[m.group('how')]}"
        for pattern, group, step in STEPS:
            if re.search(pattern, seg):
                return group, step
    tail = [s for s in segs if s not in KINDS][-2:]
    return "Other", " / ".join(tail) or (segs[-1] if segs else "?")


MAGIC = b"BTCPP4-FileLogger2"


def _xml_offset(head):
    """Where the 4-byte XML length starts: after the magic and version byte when present."""
    return len(MAGIC) + 1 if head.startswith(MAGIC) else 0


def read_btlog(path):
    """(tree XML root, first timestamp in s, list of (t_s, uid, status)). Tolerates a cut-off tail."""
    with open(path, "rb") as f:
        data = f.read()
    off = _xml_offset(data)
    if len(data) < off + 12:
        raise ValueError("too short for a .btlog")
    (n,) = struct.unpack_from("<i", data, off)
    if n <= 0 or off + 4 + n + 8 > len(data):
        raise ValueError("not a FileLogger2 .btlog (bad XML length)")
    xml = data[off + 4:off + 4 + n].decode("utf-8", errors="replace")
    (t0_us,) = struct.unpack_from("<q", data, off + 4 + n)
    try:
        root = ET.fromstring(xml)
    except ET.ParseError:
        # MoveIt Pro's BT.CPP fork allows node type names that are not valid XML element names
        # (spaces), which a strict parser refuses; read the node tags one by one instead.
        root = _loose_tree(xml)
    body = memoryview(data)[off + 12 + n:]
    records = []
    usable = len(body) - len(body) % 9
    for i in range(0, usable, 9):
        rec = body[i:i + 9]
        offset = int.from_bytes(rec[0:6], "little")
        uid = int.from_bytes(rec[6:8], "little")
        records.append(((t0_us + offset) / 1e6, uid, rec[8]))
    return root, t0_us / 1e6, records


_ATTR = re.compile(r'([A-Za-z_][\w.:-]*)="([^"]*)"')


def _loose_tree(xml):
    """A flat ElementTree of every tag carrying _uid, built without a strict XML parse."""
    import html as _html
    root = ET.Element("root")
    for m in re.finditer(r'<([^<>]*?\b_uid="\d+"[^<>]*)>', xml):
        text = m.group(1).rstrip("/")
        first_attr = _ATTR.search(text)
        tag = (text[:first_attr.start()] if first_attr else text).strip() or "Node"
        el = ET.SubElement(root, "node")
        el.set("_tag", tag)
        for k, v in _ATTR.findall(text):
            el.set(k, _html.unescape(v))
    return root


def _node_type(el):
    if el.get("_tag"):
        return el.get("ID") or el.get("_tag")
    return el.get("ID") or el.tag


def plans_from_btlog(path):
    """Every planning node interval in one .btlog, oldest first."""
    root, t0, records = read_btlog(path)
    nodes = {}

    def visit(el, base):
        # Upstream BT.CPP puts _fullPath on every node. MoveIt Pro's fork writes each subtree instance
        # as its own <BehaviorTree _fullpath="..."> and leaves the path off ordinary nodes, so a node's
        # path is the enclosing instance's path plus its own name.
        if el.tag == "BehaviorTree" and el.get("_fullpath") is not None:
            base = el.get("_fullpath")
        uid = el.get("_uid")
        if uid is not None:
            kind = KINDS.get(_node_type(el))
            if kind:
                full = el.get("_fullPath") or (f"{base}/{el.get('name') or _node_type(el)}" if base
                                               else el.get("name") or _node_type(el))
                nodes[int(uid)] = (kind, _node_type(el), el.get("name"), full)
        for child in el:
            visit(child, base)

    visit(root, "")
    plans, open_at = [], {}
    for t, uid, status in records:
        if uid not in nodes:
            continue
        if status == 1:
            open_at.setdefault(uid, t)
        elif uid in open_at and status in (0, 2, 3):
            start = open_at.pop(uid)
            kind, node_type, name, full_path = nodes[uid]
            group, step = step_of(full_path)
            plans.append({
                "start": start, "end": t, "duration": round(t - start, 4),
                "outcome": {2: "success", 3: "failure", 0: "halted"}[status],
                "kind": kind, "node": node_type, "name": name, "path": full_path,
                "group": group, "step": step,
            })
    for uid, start in open_at.items():  # still running when the file ends
        kind, node_type, name, full_path = nodes[uid]
        group, step = step_of(full_path)
        plans.append({"start": start, "end": None, "duration": None, "outcome": "unfinished", "kind": kind,
                      "node": node_type, "name": name, "path": full_path, "group": group, "step": step})
    plans.sort(key=lambda p: p["start"])
    return {"file": os.path.basename(path), "start": t0, "end": records[-1][0] if records else t0,
            "plans": plans, "planning_nodes": len(nodes)}


def find_btlogs(directory, t_from, t_to, slack=15.0):
    """The .btlog files that started within [t_from - slack, t_to]."""
    out = []
    for path in sorted(glob.glob(os.path.join(os.path.expanduser(directory), "*.btlog"))):
        try:
            with open(path, "rb") as f:
                off = _xml_offset(f.read(len(MAGIC) + 1))
                f.seek(off)
                (n,) = struct.unpack("<i", f.read(4))
                f.seek(off + 4 + n)
                (t0_us,) = struct.unpack("<q", f.read(8))
        except (OSError, struct.error, ValueError):
            continue
        if t_from - slack <= t0_us / 1e6 <= t_to:
            out.append(path)
    return out
