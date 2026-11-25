#!/usr/bin/env python3
"""Run Finger Length Pick Trial (2F-85 Sim) over product layouts and targets; append a CSV.

One finger length per run: the length is fixed at stack start by the
robotiq_2f85_finger_extension_mm urdf_param in config/config.yaml. To compare lengths, set it,
restart the stack, and run this again with the matching --extension-mm; every run appends to the
same CSV. See design_docs/robotiq_2f85_finger_extensions.md.

From the host (the script re-runs itself in the drivers container, where ROS is set up):

    src/picknik_009_ur5e_2f85_config_sim/scripts/finger_length_sweep.py --extension-mm 20 \\
        --keyframes default gap_30mm gap_20mm gap_10mm --targets soup pudding --repeats 2

Before anything runs, it checks the running stack's grasp_link offset against --extension-mm,
so a result cannot be filed under the wrong length. Before each trial it waits for the
Objective server to be idle and stops if another Objective is running: /do_objective preempts
whatever runs, so this never sends a goal over the operator's run.

Back on the host, each trial's window of the runtime log is saved to
finger_length_trials/logs/<run_id>_<trial>.log and classified into classified.csv: how many
planning attempts the 2F-85's base or knuckles were blocked by a neighbouring product
(MoveIt's "collisions detected between '<link>' and 'shelf_product_<i>'"), other planning
failures, and an outcome. The runtime log goes when the stack restarts, so this must run before
the next restart; --classify-only rebuilds classified.csv from the saved excerpts.
"""

import argparse
import csv
import datetime
import os
import subprocess
import sys
import re
import time
import uuid
from pathlib import Path

OBJECTIVE = "Finger Length Pick Trial (2F-85 Sim)"
# Sent inline, read fresh for every trial: the Objective server keeps the XML it loaded at start
# and does not see an edit made through the install symlink, so harness fixes apply without a
# restart this way.
OBJECTIVE_XML = Path(__file__).resolve().parents[1] / "objectives" / "finger_length_pick_trial.xml"
STOCK_GRASP_LINK_Z = 0.134  # robotiq_85_base_link -> grasp_link with stock tips (the URDF xacro)
HEARTBEAT_TOPIC = "/objective_server_heartbeat"
CONTAINER = os.environ.get("CONTAINER", "moveit_pro-drivers-1")
RUNTIME_CONTAINER = os.environ.get("RUNTIME_CONTAINER", "moveit_pro-runtime-1")
WORKSPACE_IN_CONTAINER = "~/user_ws"
FIELDS = [
    "run_id", "trial", "start_utc", "end_utc", "extension_mm", "keyframe", "target", "repeat",
    "detector", "start_waypoint", "success", "error_code", "error_message", "duration_s",
]
CLASSIFIED_FIELDS = FIELDS + [
    "outcome", "knuckle_blocks", "knuckle_links", "other_collision_blocks", "other_collisions",
    "pose_ik_blocks", "path_ik_blocks", "other_blocks", "target_tried", "planned_grasp",
    "extraction_failed", "not_aligned",
]
# Gripper links that may never touch a neighbour (plan_2f85_linear_approach.xml allows only the
# finger tips and, on the straight-in, the finger links). finger_link is counted too, for the
# free-space and pre-grasp stages where it is not allowed either.
KNUCKLE_LINK = re.compile(r"robotiq_85_(base_link|(left|right)_(inner_knuckle|knuckle|finger)_link)$")
NEIGHBOUR = re.compile(r"shelf_product_\d+$")
ANSI = re.compile(r"\x1b\[[0-9;]*m")
COLLISION = re.compile(r"collisions detected between '([^']+)' and '([^']+)'")


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--extension-mm", type=int, required=True, choices=(0, 10, 20, 30),
                        help="the finger extension the running stack was started with")
    parser.add_argument("--keyframes", nargs="+", default=["default", "gap_30mm", "gap_20mm", "gap_10mm"])
    parser.add_argument("--targets", nargs="+", default=["soup", "pudding"])
    parser.add_argument("--repeats", type=int, default=1)
    parser.add_argument("--detector", default="gemini")
    parser.add_argument("--start-waypoint", default="Middle Shelf Start",
                        help="the view each trial perceives from and returns to")
    parser.add_argument("--out", default="finger_length_trials/trials.csv",
                        help="CSV, relative to the workspace root (appended to)")
    parser.add_argument("--trial-timeout", type=float, default=600.0, help="seconds per trial")
    parser.add_argument("--classify-only", action="store_true",
                        help="rebuild classified.csv from --out and the saved log excerpts; run nothing")
    parser.add_argument("--run-id", default="", help=argparse.SUPPRESS)  # set by the host
    return parser.parse_args()


def classify(text, target, success):
    """Failure reasons in one trial's runtime-log excerpt.

    Counts each PlanMTCTask failure once: the "Failing stage(s) (solutions found / failures):"
    block of its error (MTC also prints the stage tree, with the same lines, before it).
    """
    lines = [ANSI.sub("", line) for line in text.splitlines()]
    payload = [line.split("] ", 1)[1] if line.startswith("[") and "] " in line else line for line in lines]
    blocks = []
    for i, line in enumerate(payload):
        if "Failing stage(s) (solutions found / failures):" not in line:
            continue
        block = []
        for follow in payload[i + 1:]:
            if not follow.startswith(" ") or not follow.strip():
                break
            block.append(follow.strip())
        blocks.append(block)
    knuckle, knuckle_links, other_collision, others = 0, set(), [], []
    pose_ik = path_ik = other = 0
    for block in blocks:
        joined = " ".join(block)
        pairs = COLLISION.findall(joined)
        if any(KNUCKLE_LINK.search(a) and NEIGHBOUR.search(b) or KNUCKLE_LINK.search(b) and NEIGHBOUR.search(a)
               for a, b in pairs):
            knuckle += 1
            knuckle_links.update(a if KNUCKLE_LINK.search(a) else b for a, b in pairs
                                 if KNUCKLE_LINK.search(a) or KNUCKLE_LINK.search(b))
        elif pairs:
            other_collision.append(f"{pairs[0][0]}-{pairs[0][1]}")
        elif "pose IK (" in joined:
            pose_ik += 1
        elif "Path IK did not find" in joined:
            path_ik += 1
        else:
            other += 1
            others.append(joined[:80])
    text = "\n".join(payload)
    tried = re.search(rf"trying {re.escape(target)}\b", text) is not None
    planned = re.search(rf"{re.escape(target)}: (\w+ grasp planned \([^)]*\))", text)
    extraction = "no straight way out" in text
    not_aligned = "Not re-aligned at the pre-grasp" in text
    nothing_seen = "nothing to pick from this view" in text
    if success:
        outcome = "success_after_knuckle_block" if knuckle else "success"
    elif planned:
        outcome = "execution_failed"
    elif not tried and nothing_seen:
        outcome = "perception_miss"
    elif not tried:
        outcome = "failed_before_planning"
    elif knuckle:
        outcome = "knuckle_blocked"
    else:
        outcome = "blocked_other"
    return {
        "outcome": outcome, "knuckle_blocks": knuckle, "knuckle_links": " ".join(sorted(knuckle_links)),
        "other_collision_blocks": len(other_collision), "other_collisions": " ".join(sorted(set(other_collision))),
        "pose_ik_blocks": pose_ik, "path_ik_blocks": path_ik, "other_blocks": other,
        "target_tried": tried, "planned_grasp": planned.group(1) if planned else "",
        "extraction_failed": extraction, "not_aligned": not_aligned,
    }


def excerpt_path(out, row):
    return out.parent / "logs" / f"{row['run_id']}_{int(row['trial']):03d}.log"


def save_excerpt(out, row):
    """The runtime log over the trial, with a little margin, to logs/<run_id>_<trial>.log."""
    start = datetime.datetime.fromisoformat(row["start_utc"]) - datetime.timedelta(seconds=1)
    end = datetime.datetime.fromisoformat(row["end_utc"]) + datetime.timedelta(seconds=2)
    stamp = lambda t: t.strftime("%Y-%m-%dT%H:%M:%S.%fZ")
    logs = subprocess.run(
        ["docker", "logs", "--since", stamp(start), "--until", stamp(end), RUNTIME_CONTAINER],
        capture_output=True, text=True, errors="replace",
    )
    path = excerpt_path(out, row)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(logs.stdout + logs.stderr)


def write_classified(out, run_id=None):
    """Classify this run's rows (from fresh excerpts), or every row (--classify-only)."""
    with out.open(newline="") as handle:
        rows = [r for r in csv.DictReader(handle) if r.get("run_id")]
    classified = out.parent / "classified.csv"
    kept = []
    if run_id is not None and classified.exists():
        with classified.open(newline="") as handle:
            kept = [r for r in csv.DictReader(handle) if r["run_id"] != run_id]
    results = []
    for row in rows:
        if run_id is not None and row["run_id"] != run_id:
            continue
        if run_id is not None:
            save_excerpt(out, row)
        path = excerpt_path(out, row)
        if not path.exists():
            print(f"no log excerpt for {row['run_id']} trial {row['trial']}; skipped", file=sys.stderr)
            continue
        results.append({**row, **classify(path.read_text(), row["target"], row["success"] == "True")})
    with classified.open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=CLASSIFIED_FIELDS)
        writer.writeheader()
        writer.writerows(kept + results)
    for r in results:
        print(f"  {r['extension_mm']} mm {r['keyframe']:9s} {r['target']:8s} #{r['repeat']}: {r['outcome']:28s} "
              f"knuckle {r['knuckle_blocks']} ({r['knuckle_links']}) other-coll {r['other_collision_blocks']} "
              f"poseIK {r['pose_ik_blocks']} pathIK {r['path_ik_blocks']} other {r['other_blocks']}")
    print(f"classified {len(results)} trials into {classified}")


def workspace_root():
    return Path(__file__).resolve().parents[3]


def run_in_container(args):
    """Re-run this script in the drivers container, then classify the trials it ran."""
    script = Path(__file__).resolve()
    relative = script.relative_to(workspace_root())
    run_id = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ") + "_" + uuid.uuid4().hex[:4]
    command = [
        "docker", "exec", "-i", "-u", f"{os.getuid()}:{os.getgid()}", CONTAINER, "bash", "-c",
        "source ~/.moveit-pro-bashrc >/dev/null 2>&1; "
        f'cd {WORKSPACE_IN_CONTAINER} && python3 -u {relative} "$@"',
        "finger_length_sweep", *sys.argv[1:], "--run-id", run_id,
    ]
    code = subprocess.call(command)
    out = workspace_root() / args.out
    if out.exists():
        write_classified(out, run_id)
    sys.exit(code)


def main():
    args = parse_args()  # on the host too, so a bad flag fails before the container hop
    if args.classify_only:
        write_classified(workspace_root() / args.out)
        return
    try:
        import rclpy  # noqa: F401
    except ImportError:
        run_in_container(args)
    if not args.run_id:
        sys.exit("run this from the host: it classifies the trials from the runtime log afterwards")

    import rclpy
    import tf2_ros
    from moveit_studio_agent_msgs.msg import ObjectiveServerStatus
    from moveit_studio_sdk_msgs.action import DoObjectiveSequence
    from rclpy.action import ActionClient
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.qos import QoSProfile
    from rclpy.time import Time

    rclpy.init()
    node = Node("finger_length_sweep")
    heartbeat = {"msg": None}
    node.create_subscription(ObjectiveServerStatus, HEARTBEAT_TOPIC,
                             lambda msg: heartbeat.update(msg=msg), QoSProfile(depth=1))
    tf_buffer = tf2_ros.Buffer()
    tf2_ros.TransformListener(tf_buffer, node)

    def spin_for(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)

    # The running finger length, from TF.
    deadline = time.monotonic() + 15.0
    transform = None
    while transform is None and time.monotonic() < deadline:
        spin_for(0.5)
        try:
            transform = tf_buffer.lookup_transform("robotiq_85_base_link", "grasp_link", Time(), Duration(seconds=0.5))
        except tf2_ros.TransformException:
            pass
    if transform is None:
        sys.exit("no robotiq_85_base_link -> grasp_link transform: is the 2F-85 sim running?")
    running_mm = round((transform.transform.translation.z - STOCK_GRASP_LINK_Z) * 1000.0)
    if running_mm != args.extension_mm:
        sys.exit(f"the running stack has {running_mm} mm finger extension, not --extension-mm {args.extension_mm}; "
                 "set robotiq_2f85_finger_extension_mm in config/config.yaml and restart, or fix the flag")

    client = ActionClient(node, DoObjectiveSequence, "/do_objective")
    if not client.wait_for_server(timeout_sec=10.0):
        sys.exit("no /do_objective action server")

    def wait_idle(timeout=30.0):
        """True once a heartbeat says nothing is running; False if one keeps saying it is."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            spin_for(0.5)
            msg = heartbeat["msg"]
            if msg is not None and msg.objective_status not in (
                ObjectiveServerStatus.OBJECTIVE_STATUS_RUNNING,
                ObjectiveServerStatus.OBJECTIVE_STATUS_LOADING,
                ObjectiveServerStatus.OBJECTIVE_STATUS_UNKNOWN,
            ):
                return True
        return False

    def trial_xml(values):
        """The trial Objective with this trial's values as its port defaults."""
        import xml.etree.ElementTree as ET
        root = ET.fromstring(OBJECTIVE_XML.read_text())
        model = root.find(f"./TreeNodesModel/SubTree[@ID='{OBJECTIVE}']")
        for name, value in values.items():
            port = model.find(f"./input_port[@name='{name}']")
            if port is None:
                sys.exit(f"{OBJECTIVE_XML} has no input port {name}")
            port.set("default", value)
        return ET.tostring(root, encoding="unicode")

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    if out.exists():
        with out.open(newline="") as handle:
            header = next(csv.reader(handle), [])
        if header != FIELDS:  # columns changed: keep the old file whole rather than append misaligned rows
            out.rename(out.with_name(f"{out.stem}_before_{args.run_id}{out.suffix}"))
    new_file = not out.exists()
    trial = 0
    with out.open("a", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=FIELDS)
        if new_file:
            writer.writeheader()
        # One reset and one pick per trial. A keyframe naming a product's row (gap_40mm_soup_row2)
        # is the second or third pick of that column.
        plan = [(keyframe, target, repeat) for keyframe in args.keyframes for target in args.targets
                for repeat in range(args.repeats)]
        for keyframe, target, repeat in plan:
            if not wait_idle():
                msg = heartbeat["msg"]
                sys.exit(f"stopping: an Objective is running ({msg.objective_name if msg else 'no heartbeat'}); "
                         "nothing was sent")
            goal = DoObjectiveSequence.Goal()
            goal.objective_xml_string = trial_xml({
                "keyframe": keyframe, "target_product": target,
                "detector": args.detector, "start_waypoint": args.start_waypoint,
            })
            print(f"[{args.extension_mm} mm] {keyframe} {target} #{repeat + 1} ...", flush=True)
            trial += 1
            start_utc = datetime.datetime.now(datetime.timezone.utc)
            start = time.monotonic()
            future = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(node, future, timeout_sec=30.0)
            handle_ = future.result()
            if handle_ is None or not handle_.accepted:
                sys.exit("the trial goal was rejected")
            result_future = handle_.get_result_async()
            rclpy.spin_until_future_complete(node, result_future, timeout_sec=args.trial_timeout)
            duration = time.monotonic() - start
            if not result_future.done():
                handle_.cancel_goal_async()
                spin_for(2.0)
                code, message = "timeout", f"no result after {args.trial_timeout:.0f} s; cancelled"
            else:
                result = result_future.result().result
                code = result.error_code.val
                message = " ".join(result.error_message.split())
            success = code == 1
            print(f"    {'OK' if success else 'FAILED'} in {duration:.0f} s {'' if success else message[:200]}",
                  flush=True)
            writer.writerow({
                "run_id": args.run_id, "trial": trial, "start_utc": start_utc.isoformat(),
                "end_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
                "extension_mm": args.extension_mm, "keyframe": keyframe, "target": target,
                "repeat": repeat + 1, "detector": args.detector, "start_waypoint": args.start_waypoint, "success": success,
                "error_code": code, "error_message": message, "duration_s": round(duration, 1),
            })
            handle.flush()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
