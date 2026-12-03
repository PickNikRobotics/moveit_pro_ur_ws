#!/usr/bin/env python3
"""Record every run of the unshelve demo (default: Order Fulfillment Demo (GPU)) for cycle timing.

Passive: it only subscribes, never calls a service or sends a goal, so it is safe while the arm
runs. Each run of a watched Objective becomes one JSON-lines file in --out, holding what
cycle_time_phases.py needs to split each pick into Prepare Unshelve, Perception, Shelf Pick,
Retreat, Move to Bag and Bag and to say why candidates did not plan and picks failed:

  /objective_server_heartbeat        when the Objective starts and ends, and how
  /unshelve/cycle_event              the 2F-85 phase markers (exact times)
  /unshelve/pick_record              planned / saved / discarded, with product and detector
  /failure_reason_collector          every Behavior log line (LogMessage, planner errors)
  /behavior_tree_status              node status, sampled by the objective server: view moves and
                                     detection inside Perception
  JTAC follow_joint_trajectory status the carry's goals: where the lift / back-out ends and the
                                     free-space move to the bag starts

After each pick it prints the phase times and any candidate that did not plan; after each run a
summary. Plot the runs with scripts/cycle_time_report.py on the host.

Run inside the Runtime container as the host user, or from the host with
scripts/cycle_time_monitor.sh. Long-running; Ctrl-C stops it. Restart it after a stack restart.
"""

import argparse
import collections
import datetime as dt
import json
import os
import re
import socket
import sys
import threading
import time

import rclpy
import rclpy.executors
from action_msgs.msg import GoalStatusArray
from moveit_studio_agent_msgs.msg import BehaviorTreeStatus, Log, ObjectiveServerStatus
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cycle_time_phases as ctp  # noqa: E402

DEFAULT_OBJECTIVES = ["Order Fulfillment Demo (GPU)"]
DEFAULT_OUT = "~/.local/share/moveit_pro/cycle_times"
JTAC_STATUS = "/joint_trajectory_admittance_controller/follow_joint_trajectory/_action/status"
TERMINAL = {"Success", "Failure", "Cancelled"}
HEARTBEAT_LOST_S = 10.0
PRE_START_S = 3.0  # events this long before the Running heartbeat still belong to the run


def stamp(t):
    return t.sec + t.nanosec * 1e-9


def slug(text):
    return re.sub(r"[^A-Za-z0-9]+", "_", text).strip("_").lower()[:60] or "objective"


class Run:
    def __init__(self, path, objective, execution_id, t):
        self.path, self.objective, self.execution_id, self.t0 = path, objective, execution_id, t
        self.file = open(path, "w", encoding="utf-8")
        self.events = []
        self.status = None
        self.printed_picks = 0
        self.printed_cands = 0
        self.printed_prepare = False

    def write(self, ev):
        self.events.append(ev)
        self.file.write(json.dumps(ev, separators=(",", ":")) + "\n")
        self.file.flush()

    def close(self):
        self.file.close()


class CycleTimeMonitor(Node):
    def __init__(self, args):
        super().__init__("cycle_time_monitor")
        self.args = args
        self.out = os.path.expanduser(args.out)
        os.makedirs(self.out, exist_ok=True)
        self.objectives = set(args.objective or DEFAULT_OBJECTIVES)
        self.run = None
        self.last_closed = None
        self.last_heartbeat = time.time()
        self.ring = collections.deque()
        self.bt_status, self.bt_meta, self.bt_exec = {}, {}, None
        self.fjt_status = {}
        self._deferred = []

        reliable = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE)
        best_effort = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(ObjectiveServerStatus, "/objective_server_heartbeat", self.on_heartbeat, 10)
        self.create_subscription(String, "/unshelve/cycle_event", self.on_cycle_event, reliable)
        self.create_subscription(String, "/unshelve/pick_record", self.on_pick_record, reliable)
        self.create_subscription(Log, "/failure_reason_collector", self.on_log, reliable)
        if not args.no_bt_status:
            self.create_subscription(BehaviorTreeStatus, "/behavior_tree_status", self.on_bt, best_effort)
        self.create_subscription(GoalStatusArray, JTAC_STATUS, self.on_fjt, latched)
        self.create_timer(1.0, self.on_timer)
        self.stdin_closed = False
        if args.exit_on_stdin_eof:
            # docker exec does not pass Ctrl-C into the container; the closed stdin is the signal.
            threading.Thread(target=self._wait_stdin_eof, daemon=True).start()
        names = "any Objective" if args.any else ", ".join(sorted(self.objectives))
        self.get_logger().info(f"Watching for {names}; runs go to {self.out}")

    # ---- bookkeeping -------------------------------------------------------------------------

    def matches(self, name):
        return bool(name) and (self.args.any or name in self.objectives)

    def record(self, ev, t=None):
        ev["t"] = time.time() if t is None else t
        if self.run is not None:
            self.run.write(ev)
            return True
        if ev["src"] not in ("bt", "bt_nodes"):
            self.ring.append(ev)
            while self.ring and self.ring[0]["t"] < ev["t"] - PRE_START_S:
                self.ring.popleft()
        return False

    def start_run(self, name, execution_id, t):
        started = dt.datetime.fromtimestamp(t).strftime("%Y%m%d_%H%M%S")
        path = os.path.join(self.out, f"{started}_{slug(name)}.jsonl")
        self.run = Run(path, name, execution_id, t)
        self.bt_status, self.bt_meta, self.bt_exec = {}, {}, execution_id
        self.run.write({"t": t, "src": "meta", "version": 1, "objective": name, "execution_id": execution_id,
                        "config": os.environ.get("MOVEIT_CONFIG_PACKAGE"), "host": socket.gethostname(),
                        "file": os.path.basename(path)})
        for ev in self.ring:
            if ev["t"] >= t - PRE_START_S:
                self.run.write(ev)
        self.ring.clear()
        print(f"\n=== {name} started {dt.datetime.fromtimestamp(t):%H:%M:%S}  ->  {path}", flush=True)

    def end_run(self, reason, status=None):
        run, self.run = self.run, None
        run.write({"t": time.time(), "src": "end", "reason": reason, "status": status})
        run.close()
        self.last_closed = run.execution_id or run.path
        try:
            self.print_progress(run, final=True)
            print("\n".join(ctp.summary_lines(ctp.analyze(run.events))), flush=True)
        except Exception as exc:  # never lose the recording over a report bug
            print(f"(summary failed: {exc})", flush=True)
        print(f"=== recorded {run.path}\n    plot with: python3 scripts/cycle_time_report.py --open\n", flush=True)

    def print_progress(self, run, final=False):
        res = ctp.analyze(run.events)
        if not run.printed_prepare and res["prepare"]["duration"] is not None:
            print(f"  Prepare Unshelve {res['prepare']['duration']:.1f} s", flush=True)
            run.printed_prepare = True
        for c in res["plan_failures"][run.printed_cands:]:
            print(ctp.candidate_line(c), flush=True)
        run.printed_cands = len(res["plan_failures"])
        done = [p for p in res["picks"] if final or p["outcome"] in ("saved", "discarded")]
        for p in done[run.printed_picks:]:
            print(ctp.pick_line(p), flush=True)
        run.printed_picks = len(done)

    # ---- callbacks ---------------------------------------------------------------------------

    def on_heartbeat(self, msg):
        t = time.time()
        self.last_heartbeat = t
        name, eid, status = msg.objective_name, msg.execution_id, msg.objective_status
        key = eid or name
        if self.run is not None:
            same = (eid == self.run.execution_id) if eid and self.run.execution_id else name == self.run.objective
            if not same:
                self.end_run("another objective started", self.run.status)
            else:
                if status != self.run.status:
                    self.run.status = status
                    self.record({"src": "objective", "status": status, "name": name}, t)
                if status in TERMINAL or status == "Idle":
                    self.end_run("objective ended", status)
                return
        if status == "Running" and self.matches(name) and key != self.last_closed:
            self.start_run(name, eid, t)
            self.run.status = status
            self.record({"src": "objective", "status": status, "name": name}, t)

    def _wait_stdin_eof(self):
        try:
            while sys.stdin.buffer.read(4096):
                pass
        except (OSError, ValueError):
            pass
        self.stdin_closed = True

    def on_timer(self):
        if self.stdin_closed:
            rclpy.try_shutdown()
            return
        if self.run is not None and time.time() - self.last_heartbeat > HEARTBEAT_LOST_S:
            self.end_run("objective server heartbeat lost", self.run.status)

    def on_cycle_event(self, msg):
        self.record({"src": "cycle_event", "text": msg.data, "data": ctp.parse_kv(msg.data)})

    def on_pick_record(self, msg):
        data = ctp.parse_kv(msg.data)
        keep = {k: data[k] for k in ("event", "run", "product", "mode", "detector", "dataset", "recording_id",
                                       "plan", "beside")
                if k in data}
        if self.record({"src": "pick_record", "data": keep}) and keep.get("event") in ("planned", "saved", "discarded"):
            self.print_progress(self.run)

    def on_log(self, msg):
        self.record({"src": "log", "level": int(msg.log_level), "text": msg.message})

    def on_bt(self, msg):
        if self.run is None:
            return
        if self.run.execution_id and msg.execution_id and msg.execution_id != self.run.execution_id:
            return
        try:
            data = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        t = stamp(msg.ros_timestamp) or time.time()
        if isinstance(data, dict) and "updates" in data and "uid" not in data:
            for u in data.get("updates", []):
                self._bt_change(str(u.get("uid")), u.get("status"), t)
            return
        new_meta = {}
        stack = [(data, None)]
        while stack:
            node, parent = stack.pop()
            if not isinstance(node, dict) or "uid" not in node:
                continue
            uid = str(node["uid"])
            meta = [node.get("name"), node.get("registrationName"), node.get("subtreeId"), parent]
            if self.bt_meta.get(uid) != meta:
                self.bt_meta[uid] = meta
                new_meta[uid] = meta
            self._bt_change(uid, node.get("status"), t, defer=True)
            for child in node.get("children", []) or []:
                stack.append((child, uid))
        if new_meta:
            self.record({"src": "bt_nodes", "nodes": new_meta}, t)
        for ev in self._deferred:
            self.record(ev, t)
        self._deferred = []

    def _bt_change(self, uid, status, t, defer=False):
        if status is None or self.bt_status.get(uid) == status:
            return
        first = uid not in self.bt_status
        self.bt_status[uid] = status
        if first and status == "Idle":
            return
        ev = {"src": "bt", "uid": uid, "st": status}
        if defer:  # after the bt_nodes line, so a reader knows the node before its status
            ev["t"] = t
            self._deferred.append(ev)
        else:
            self.record(ev, t)

    def on_fjt(self, msg):
        for s in msg.status_list:
            gid = bytes(s.goal_info.goal_id.uuid).hex()
            if self.fjt_status.get(gid) == s.status:
                continue
            self.fjt_status[gid] = s.status
            self.record({"src": "fjt", "goal": gid, "status": int(s.status), "stamp": stamp(s.goal_info.stamp)})
        if len(self.fjt_status) > 500:
            live = {bytes(s.goal_info.goal_id.uuid).hex() for s in msg.status_list}
            self.fjt_status = {k: v for k, v in self.fjt_status.items() if k in live}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--objective", action="append",
                    help="Objective name to record (repeatable). Default: Order Fulfillment Demo (GPU).")
    ap.add_argument("--any", action="store_true", help="Record every Objective that runs.")
    ap.add_argument("--out", default=DEFAULT_OUT, help=f"Directory for run files (default {DEFAULT_OUT}).")
    ap.add_argument("--no-bt-status", action="store_true",
                    help="Do not subscribe to /behavior_tree_status (no moves / detection split).")
    ap.add_argument("--exit-on-stdin-eof", action="store_true",
                    help="Stop when stdin closes (set by cycle_time_monitor.sh, so Ctrl-C on the host stops it).")
    args = ap.parse_args()
    rclpy.init()
    node = CycleTimeMonitor(args)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node.run is not None:
            node.end_run("monitor stopped", node.run.status)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
