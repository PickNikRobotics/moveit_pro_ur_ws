#!/usr/bin/env python3
"""Turn one recorded Unshelve Product Loop run into per-pick phase times and failure records.

Shared by cycle_time_monitor.py (live, inside the Runtime container) and cycle_time_report.py (on
the host). Standard library only, so the host needs nothing installed.

A run file is JSON lines written by cycle_time_monitor.py, one event per line, each with "t" (host
clock, seconds) and "src":

  meta         first line: objective, execution id, config package
  objective    an objective server heartbeat status change (Running, Success, ...)
  cycle_event  /unshelve/cycle_event marker (event=pick_start;product=... parsed into "data")
  pick_record  /unshelve/pick_record record (event=planned / saved / discarded)
  log          /failure_reason_collector line: every Behavior log, LogMessage included
  bt_nodes     uid -> [name, registration name, subtree id, parent uid] for the status tree
  bt           one Behavior Tree node status change (uid, st), sampled by the objective server
  fjt          one JTAC FollowJointTrajectory goal status change (goal, status, stamp = accept time)
  end          last line: why the recording stopped

See design_docs/cycle_time_monitor.md for what each phase spans and why.
"""

import json
import re

PHASES = [
    ("perception", "Perception"),
    ("shelf_pick", "Shelf Pick"),
    ("retreat", "Retreat"),
    ("move_to_bag", "Move to Bag"),
    ("bag", "Bag"),
]
PERCEPTION_PARTS = [
    ("moves", "View moves"),
    ("detection", "Detection"),
    ("planning", "Planning"),
]

# Status-tree node names (the BT XML name attribute, or the ID when there is none).
DETECTION_NODES = {"LookAndFind"}
DETECTOR_REGISTRATIONS = {"GetPointsFromGraspScout", "GeminiResponseStep"}
SAM3_SUBTREES = {"Get SAM3 Masks"}
# ReturnThenSettle, not its parent ReturnWhileRemovingKeepouts: that Parallel also holds the plan
# made on the way back, and a pick waiting at the view for that plan was counted as moves.
MOVE_NODES = {
    "MoveToView",
    "ReturnThenSettle",
    "ReturnToStartAfterFailure",
    "BackToStartWhenDone",
}
PREPARE_SUBTREES = {"Prepare Unshelve"}

LOG_RE = re.compile(r"^(?:(?P<src>.*?) )?(?P<lvl>Error|Warning|Info|Debug): (?P<msg>.*)$", re.S)
LOG_ERROR, LOG_WARN, LOG_INFO = 1, 2, 3

# Plan Shelf Pick (2F-85) and Unshelve Product Loop log lines, matched on the message text.
RE_LOOKING = re.compile(r"Unshelve Product Loop: looking from (?P<view>.+?)\.$")
RE_NOTHING_FROM_VIEW = re.compile(r"Unshelve Product Loop: nothing to pick from (?P<view>.+?)\.$")
RE_TRYING = re.compile(r"Unshelve Object \(2F-85\): trying (?P<product>\S+)")
RE_PLANNED = re.compile(r"^(?P<product>\S+): (?P<mode>\w+) grasp planned \((?P<how>.*)\)\.?$")
RE_SKIPPED_CATALOG = re.compile(r"^(?P<product>\S+): skipped, (?P<why>.*)$")
# Skips and deferrals that are not size problems (checked before RE_SKIPPED_CATALOG).
RE_EDGE_SKIP = re.compile(r"^(?P<product>\S+): skipped, its point is at \S+ across the image")
RE_STACKED_SKIP = re.compile(r"^(?P<product>\S+): skipped, another product is stacked on it")
# Plan Shelf Pick's clear-path check (now, or remembered since the last pick) and a product that
# could not be re-aligned at the pre-grasp since the last pick.
RE_BLOCKED_SKIP = re.compile(r"^(?P<product>\S+): skipped, something st(?:ands|ood) in the way in")
RE_REFUSED_SKIP = re.compile(r"^(?P<product>\S+): skipped, it could not be re-aligned at the pre-grasp")
# The Shopping List demo's order start (Unshelve Product Loop's wait_for_orders, or the older
# looping favourite): a recording can hold several orders.
RE_FILLING_ORDER = re.compile(r"Order Fulfillment Demo: filling order (\d+)\.")
RE_TIPPED = re.compile(r"looks lower than its catalog height \(tipped over\?\); it waits for a fresh detection")
RE_DEFERRED = re.compile(r"it waits for a fresh detection")
RE_CROWDED = re.compile(r"^(?P<product>\S+): tried later(?: before perception)?, a (?P<by>\S+) (?:stands \S+ m along the rack|is \S+ across the image) from it")
RE_LABEL_SIZE = re.compile(r"^(?P<product>\S+): skipped, the label does not fit the points: (?P<why>.*?);")
RE_RELABEL = re.compile(r"^(?P<product>\S+): relabelled as (?P<to>\S+), the label does not fit the points: (?P<why>.*?);")
RE_UNREACHABLE = re.compile(r"^(?P<product>\S+): skipped, it did not plan from this spot earlier")
RE_LABEL_FITS = re.compile(r"^(?P<product>\S+): the label fits the points: (?P<why>.*)$")
RE_NO_WAY_OUT = re.compile(r"^(?P<product>\S+): the approach planned, but no straight way out")
RE_NOT_WANTED = re.compile(
    r"^(?P<product>\S+) is not(?: one of the collection products|, or no longer, on the shopping list)")
RE_RUNG = re.compile(r"^(?P<product>\S+): no (?:straight-in )?approach planned")
RE_NOTHING_HERE = re.compile(r"Unshelve Object \(2F-85\): nothing to pick from this view")
RE_COLLISION = re.compile(r"[Cc]ollision between '?(?P<a>[\w/.\-]+)'? and '?(?P<b>[\w/.\-]+)'?")
RE_FAILING_STAGES = re.compile(r"Failing stage\(s\)[^\n]*:\s*\n(?P<body>(?:[ \t]+\S[^\n]*\n?)+)")
RE_STAGE = re.compile(r"[Ss]tage '?(?P<stage>[^':,]+?)'? (?:failed|has no solutions?)")

PICK_FAILURE_PATTERNS = [
    (re.compile(r"Grasp check failed|the grasp check failed", re.I), "grasp check failed"),
    (re.compile(r"not going in without a re-alignment", re.I), "not aligned at pre-grasp"),
    (re.compile(r"protective|C1\d\d|safety", re.I), "robot stop"),
    (re.compile(r"path tolerance|goal tolerance|aborted|ExecuteMTCSolution|ExecuteTrajectory", re.I),
     "motion execution failed"),
    (re.compile(r"no carry|carry .*did not plan|did not plan", re.I), "carry not planned"),
]
STAGE_NAMES = {
    None: "before the pick started",
    "pick_start": "approach / straight in",
    "grasp": "grasp check or carry planning",
    "retreat_start": "carry execution",
    "bag_view": "carry execution (second leg)",
    "arrived_at_bag": "bagging",
    "bagging_start": "bagging",
}
END_REASONS = [
    (re.compile(r"nothing left that can be picked"), "shelf empty (nothing plannable from any view)"),
    (re.compile(r"the shopping list is complete"), "shopping list complete"),
    (re.compile(r"GraspScout trial server does not answer"), "GraspScout server not running"),
    (re.compile(r"episode\(s\) saved in"), "loop finished"),
]


def parse_kv(text):
    out = {}
    for part in (text or "").split(";"):
        if "=" in part:
            k, v = part.split("=", 1)
            out[k.strip()] = v.strip()
    return out


def split_log(text):
    """'<node> <Level>: <details>' -> (node, details)."""
    m = LOG_RE.match(text or "")
    if not m:
        return "", text or ""
    return (m.group("src") or ""), m.group("msg")


def load_run(path):
    events = []
    with open(path, encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            try:
                events.append(json.loads(line))
            except json.JSONDecodeError:
                continue  # a line cut off by a killed monitor
    events.sort(key=lambda e: e.get("t", 0.0))
    return events


def _union_length(intervals):
    total, cur_a, cur_b = 0.0, None, None
    for a, b in sorted(intervals):
        if cur_b is None or a > cur_b:
            if cur_b is not None:
                total += cur_b - cur_a
            cur_a, cur_b = a, b
        else:
            cur_b = max(cur_b, b)
    if cur_b is not None:
        total += cur_b - cur_a
    return total


def _clip(intervals, t0, t1):
    out = []
    for a, b in intervals:
        a, b = max(a, t0), min(b, t1)
        if b > a:
            out.append((a, b))
    return out


class BtIntervals:
    """Running intervals per status-tree node, from the sampled status changes."""

    def __init__(self, events, t_end):
        self.meta = {}
        for e in events:
            if e["src"] == "bt_nodes":
                self.meta.update(e["nodes"])
        open_at, self.by_uid = {}, {}
        for e in events:
            if e["src"] != "bt":
                continue
            uid, st, t = str(e["uid"]), e["st"], e["t"]
            if st == "Running":
                open_at.setdefault(uid, t)
            elif uid in open_at:
                self.by_uid.setdefault(uid, []).append((open_at.pop(uid), t))
        for uid, a in open_at.items():  # still running when the recording stopped
            self.by_uid.setdefault(uid, []).append((a, t_end))
        self.have_data = bool(self.by_uid)

    def _uids(self, names=(), registrations=(), subtrees=()):
        for uid, m in self.meta.items():
            name, reg, sub = (list(m) + [None, None, None])[:3]
            if name in names or reg in registrations or sub in subtrees:
                yield uid

    def intervals(self, t0, t1, **kw):
        out = []
        for uid in self._uids(**kw):
            out.extend(_clip(self.by_uid.get(uid, []), t0, t1))
        return out

    def length(self, t0, t1, **kw):
        return _union_length(self.intervals(t0, t1, **kw))


def _seg(a, b):
    if a is None or b is None or b < a:
        return None
    return round(b - a, 3)


def _failure_detail(messages):
    """Shortest useful reason from a list of log lines: collision pair and MTC stage when named."""
    errors = [m for lvl, m in messages if lvl == LOG_ERROR]
    pool = errors or [m for _, m in messages]
    collisions, stages = [], []
    for m in pool:
        for c in RE_COLLISION.finditer(m):
            pair = f"{c.group('a')} ↔ {c.group('b')}"
            if pair not in collisions:
                collisions.append(pair)
        for s in RE_STAGE.finditer(m):
            if s.group("stage") not in stages:
                stages.append(s.group("stage"))
        for block in RE_FAILING_STAGES.finditer(m):
            for line in block.group("body").splitlines():
                line = line.strip()
                if line and line not in stages:
                    stages.append(line)
    bits = []
    if stages:
        bits.append("stage " + ", ".join(stages[:2]))
    if collisions:
        bits.append("collision " + "; ".join(collisions[:2]))
    return "; ".join(bits)


def _candidates(logs, run_of):
    """Every product Plan Shelf Pick considered, with its outcome, from the log lines."""
    out, cur, view = [], None, None

    def close(outcome, category, t, extra=""):
        nonlocal cur
        if cur is None:
            return
        cur.update(outcome=outcome, category=category, t_end=t)
        detail = extra or _failure_detail(cur["messages"])
        cur["detail"] = detail
        cur["messages"] = [m for _, m in cur["messages"]][-6:]
        out.append(cur)
        cur = None

    def close_unplanned(t):
        # Ended by the next candidate or the end of the view, with no planned / skipped line.
        if cur is None:
            return
        texts = " ".join(m for _, m in cur["messages"])
        if cur["rungs"] or re.search(r"PlanMTCTask|[Pp]lan|MTC|IK", texts):
            close("failed", "approach not planned", t)
        else:
            close("failed", "failed before planning (see log)", t,
                  extra=(cur["messages"][-1][1][:160] if cur["messages"] else ""))

    for e in logs:
        lvl, t = e.get("level"), e["t"]
        _, msg = split_log(e.get("text", ""))
        if m := RE_LOOKING.search(msg):
            view = m.group("view")
            continue
        if m := RE_TRYING.search(msg):
            close_unplanned(t)
            cur = {"product": m.group("product"), "t": t, "view": view, "run": run_of(t),
                   "messages": [], "rungs": 0}
            continue
        if m := RE_NOT_WANTED.search(msg):
            close_unplanned(t)
            out.append({"product": m.group("product"), "t": t, "t_end": t, "view": view, "run": run_of(t),
                        "outcome": "skipped", "category": "not wanted (collection / shopping list)",
                        "detail": "", "messages": [msg]})
            continue
        if RE_NOTHING_HERE.search(msg) or RE_NOTHING_FROM_VIEW.search(msg):
            close_unplanned(t)
            continue
        if cur is None:
            continue
        if m := RE_PLANNED.search(msg):
            cur["mode"], cur["how"] = m.group("mode"), m.group("how")
            close("planned", "", t, extra=m.group("how"))
            continue
        if m := RE_RELABEL.search(msg):
            close("relabelled", f"relabelled by size as {m.group('to')}", t, extra=m.group("why"))
            continue
        if RE_UNREACHABLE.search(msg):
            close("skipped", "skipped: did not plan from this spot earlier", t)
            continue
        if m := RE_LABEL_SIZE.search(msg):
            close("failed", "label does not fit the size (wrong label?)", t, extra=m.group("why"))
            continue
        if m := RE_LABEL_FITS.search(msg):
            cur["label_check"] = m.group("why")
            continue
        if RE_EDGE_SKIP.search(msg):
            close("skipped", "skipped at the image edge (another view)", t)
            continue
        if RE_STACKED_SKIP.search(msg):
            close("skipped", "skipped: another product is stacked on it", t)
            continue
        if RE_BLOCKED_SKIP.search(msg):
            close("skipped", "skipped: something stands in the way in (clear-path check)", t)
            continue
        if RE_REFUSED_SKIP.search(msg):
            close("skipped", "skipped: could not be re-aligned earlier (until the next pick)", t)
            continue
        if RE_TIPPED.search(msg):
            close("skipped", "deferred: looks tipped over", t)
            continue
        if m := RE_CROWDED.search(msg):
            close("skipped", f"deferred: a {m.group('by')} stands inside the open fingers' reach", t)
            continue
        if RE_DEFERRED.search(msg):
            close("skipped", "deferred to a fresh detection (beside the last pick or moved)", t)
            continue
        if m := RE_SKIPPED_CATALOG.search(msg):
            close("failed", "no grasp fits (catalog size)", t, extra=m.group("why"))
            continue
        if RE_NO_WAY_OUT.search(msg):
            cur["messages"].append((lvl, msg))
            close("failed", "no way out of the shelf (extraction)", t)
            continue
        if lvl in (LOG_ERROR, LOG_WARN):
            if RE_RUNG.search(msg):
                cur["rungs"] += 1
            cur["messages"].append((lvl, msg))
    if cur is not None:
        close("unfinished", "recording ended", logs[-1]["t"] if logs else cur["t"])
    return out


def _pick_failure(stage_key, messages):
    text = " | ".join(m for _, m in messages)
    for rx, label in PICK_FAILURE_PATTERNS:
        if rx.search(text):
            if label == "carry not planned" and stage_key not in ("grasp",):
                continue
            return label
    return STAGE_NAMES.get(stage_key, "unknown")


def analyze(events):
    """One run -> dict with run info, picks (phases), candidates, plan failures and failed picks."""
    meta = next((e for e in events if e["src"] == "meta"), {})
    end_ev = next((e for e in reversed(events) if e["src"] == "end"), None)
    obj = [e for e in events if e["src"] == "objective"]
    t0 = next((e["t"] for e in obj if e.get("status") == "Running"), events[0]["t"] if events else 0.0)
    t_last = events[-1]["t"] if events else t0
    final_status = next((e["status"] for e in reversed(obj) if e.get("status") != "Running"), None)

    cyc = [e for e in events if e["src"] == "cycle_event"]
    recs = [e for e in events if e["src"] == "pick_record"]
    logs = [e for e in events if e["src"] == "log"]
    fjt = {}
    for e in events:
        if e["src"] == "fjt" and e.get("goal"):
            fjt.setdefault(e["goal"], e.get("stamp") or e["t"])
    goal_starts = sorted(fjt.values())
    bt = BtIntervals(events, t_last)

    loop_start = next((e["t"] for e in cyc if e.get("data", {}).get("event") == "loop_start"), None)
    detector = next((r["data"].get("detector") for r in recs if r["data"].get("event") == "planned"), None)
    dataset = next((r["data"].get("dataset") for r in recs if r["data"].get("dataset")), None)

    run_logs = [(e["t"], int(m.group(1))) for e in logs
                if (m := re.search(r"Unshelve run (\d+) \(", split_log(e.get("text", ""))[1]))]

    def run_of(t):
        n = None
        for tt, r in run_logs:
            if tt <= t:
                n = r
        return n

    prepare_bt = bt.intervals(t0, loop_start or t_last, subtrees=PREPARE_SUBTREES)
    prepare = {
        "start": t0,
        "end": loop_start,
        "duration": _seg(t0, loop_start),
        "subtree_duration": round(_union_length(prepare_bt), 3) if prepare_bt else None,
    }

    # Orders in this recording (the demo waits for one, fills it, waits again). Run numbers start
    # again with each order, so a record is told apart by its order as well as its run.
    order_starts = [e["t"] for e in logs if RE_FILLING_ORDER.search(split_log(e.get("text", ""))[1])]

    def order_of(t):
        return sum(1 for o in order_starts if o <= t)

    # Cycle windows: loop start, then each saved / discarded record ends one and starts the next.
    terminals, seen = [], set()
    for r in recs:
        key = (r["data"].get("event"), r["data"].get("run"), order_of(r["t"]))
        if key[0] in ("saved", "discarded") and key not in seen:
            seen.add(key)
            terminals.append(r)
    bounds = [loop_start if loop_start is not None else t0] + [r["t"] for r in terminals]
    windows = [(bounds[i], bounds[i + 1], terminals[i]) for i in range(len(terminals))]
    windows.append((bounds[-1], t_last, None))

    candidates = _candidates(logs, run_of)
    picks, searches = [], []
    for k, (ws, we, term) in enumerate(windows):
        # The first pick of an order starts when the order does, not at the end of the last
        # order's last pick: the wait for the order (and the cache refresh during it) is not
        # part of the pick.
        ws = max([ws] + [o for o in order_starts if ws < o < we])
        in_win = lambda e: ws < e["t"] <= we  # noqa: E731
        planned = next((r for r in recs if in_win(r) and r["data"].get("event") == "planned"), None)
        if planned is None and term is None:
            if we - ws > 0.5:
                searches.append({"start": ws, "end": we, "duration": round(we - ws, 3)})
            continue
        marks = {}
        for e in cyc:
            if in_win(e):
                marks.setdefault(e["data"].get("event"), e["t"])
        pdata = (planned or term)["data"]
        # How the pick was planned (fresh / pixel_cache / preplanned), from trees that send it.
        plan_how = planned["data"].get("plan") if planned else None
        plan_beside = planned["data"].get("beside") if planned else None
        product = pdata.get("product") or (term["data"].get("product") if term else None)
        outcome = term["data"]["event"] if term else "incomplete"
        t_end = term["t"] if term else we
        t_pick, t_ret = marks.get("pick_start"), marks.get("retreat_start")
        t_view, t_arr = marks.get("bag_view"), marks.get("arrived_at_bag")

        perc_end = t_pick or t_end
        phases = {"perception": _seg(ws, perc_end)}
        phases["shelf_pick"] = _seg(t_pick, t_ret or t_end) if t_pick else None
        carry_unsplit = False
        if t_ret:
            carry_end = t_arr or t_end
            leg_end = t_view or carry_end
            goals = [g for g in goal_starts if t_ret - 0.05 <= g <= leg_end]
            split = goals[-1] if len(goals) >= 2 else None
            if split is None:
                carry_unsplit = True
                phases["retreat"] = _seg(t_ret, carry_end)
                phases["move_to_bag"] = None
            else:
                phases["retreat"] = _seg(t_ret, split)
                phases["move_to_bag"] = _seg(split, carry_end)
        else:
            phases["retreat"] = phases["move_to_bag"] = None
        phases["bag"] = _seg(t_arr, t_end) if t_arr else None

        parts = None
        if bt.have_data and phases["perception"] is not None:
            moves = bt.length(ws, perc_end, names=MOVE_NODES)
            detection = bt.length(ws, perc_end, names=DETECTION_NODES)
            parts = {
                "moves": round(moves, 3),
                "detection": round(detection, 3),
                "planning": round(max(0.0, phases["perception"] - moves - detection), 3),
                "detector": round(bt.length(ws, perc_end, registrations=DETECTOR_REGISTRATIONS), 3),
                "sam3": round(bt.length(ws, perc_end, subtrees=SAM3_SUBTREES), 3),
                "views": len(bt.intervals(ws, perc_end, names=DETECTION_NODES)),
            }

        pick_from = planned["t"] if planned else ws
        pick_msgs = []
        for e in logs:
            if pick_from <= e["t"] <= t_end and e.get("level") in (LOG_ERROR, LOG_WARN):
                pick_msgs.append((e["level"], split_log(e.get("text", ""))[1]))
        stage_key = None
        for key in ("bagging_start", "arrived_at_bag", "bag_view", "retreat_start", "grasp", "pick_start"):
            if key in marks:
                stage_key = key
                break
        failure = None
        if outcome == "incomplete":
            failure = {
                "stage": STAGE_NAMES.get(stage_key, stage_key),
                "category": "stopped before the pick ended (cancelled?)",
                "messages": [m for _, m in pick_msgs][-4:],
            }
        if outcome == "discarded":
            failure = {
                "stage": STAGE_NAMES.get(stage_key, stage_key),
                "category": _pick_failure(stage_key, pick_msgs),
                "messages": [m for _, m in pick_msgs][-4:],
            }
        win_cands = [c for c in candidates if ws < c["t"] <= perc_end]
        picks.append({
            "index": len(picks) + 1,
            "run": int(pdata["run"]) if str(pdata.get("run", "")).isdigit() else run_of(ws),
            "product": product,
            "detector": pdata.get("detector") or detector,
            "mode": pdata.get("mode"),
            "plan": plan_how,
            "beside": plan_beside,
            "outcome": outcome,
            "start": ws,
            "end": t_end,
            "total": round(t_end - ws, 3),
            "phases": phases,
            "perception_parts": parts,
            "carry_unsplit": carry_unsplit,
            "markers": {k: round(v - ws, 3) for k, v in marks.items()},
            "failure": failure,
            "warnings": [m for lvl, m in pick_msgs if lvl == LOG_WARN][-4:] if outcome != "discarded" else [],
            "candidates_tried": sum(1 for c in win_cands if c["outcome"] not in ("skipped", "relabelled")),
            "candidates_failed": sum(1 for c in win_cands if c["outcome"] == "failed"),
        })

    end_reason = None
    log_msgs = [split_log(e.get("text", ""))[1] for e in logs]
    for rx, label in END_REASONS:  # most specific first; "loop finished" is the last resort
        if any(rx.search(m) for m in log_msgs):
            end_reason = label
            break
    if end_reason in (None, "loop finished") and len(picks) >= 2 \
            and all(p["outcome"] == "discarded" for p in picks[-2:]):
        end_reason = "failed picks in a row (max_consecutive_failures)"
    if final_status == "Cancelled":
        end_reason = "cancelled"
    elif end_reason is None and end_ev:
        end_reason = end_ev.get("reason")
    last_errors = [split_log(e.get("text", ""))[1] for e in logs if e.get("level") == LOG_ERROR][-3:]

    return {
        "file": meta.get("file"),
        "objective": meta.get("objective"),
        "execution_id": meta.get("execution_id"),
        "config": meta.get("config"),
        "host": meta.get("host"),
        "start": t0,
        "end": t_last,
        "duration": round(t_last - t0, 3),
        "final_status": final_status or (end_ev or {}).get("status"),
        "end_reason": end_reason,
        "last_errors": last_errors if final_status == "Failure" else [],
        "detector": detector,
        "dataset": dataset,
        "prepare": prepare,
        "picks": picks,
        "searches": searches,
        "candidates": candidates,
        "plan_failures": [c for c in candidates if c["outcome"] == "failed"],
        "bt_data": bt.have_data,
        "fjt_data": bool(goal_starts),
    }


def fmt_s(v):
    return "  -  " if v is None else f"{v:5.1f}"


def pick_line(p):
    how = f" [{p['plan']}]" if p.get("plan") else ""
    head = f"#{p['index']:<3} {str(p['product']):<10}{how} {p['outcome']:<10} {p['total']:6.1f} s"
    ph = " | ".join(f"{label} {fmt_s(p['phases'].get(key))}" for key, label in PHASES)
    pp = p.get("perception_parts")
    extra = ""
    if pp:
        extra = f"   (moves {pp['moves']:.1f}, detection {pp['detection']:.1f}, planning {pp['planning']:.1f})"
    if p.get("failure"):
        extra += f"\n      failed in {p['failure']['stage']}: {p['failure']['category']}"
        for m in p["failure"]["messages"][-2:]:
            extra += f"\n        {m[:200]}"
    return f"{head} | {ph}{extra}"


def candidate_line(c):
    where = f" from {c['view']}" if c.get("view") else ""
    detail = f": {c['detail']}" if c.get("detail") else ""
    return f"  plan failed: {c['product']}{where} - {c['category']}{detail}"


def summary_lines(run):
    saved = [p for p in run["picks"] if p["outcome"] == "saved"]
    failed = [p for p in run["picks"] if p["outcome"] not in ("saved", "incomplete")]
    incomplete = [p for p in run["picks"] if p["outcome"] == "incomplete"]
    tried = [c for c in run["candidates"] if c["outcome"] not in ("skipped", "relabelled")]
    inc = f", {len(incomplete)} incomplete" if incomplete else ""
    lines = [
        f"{run['objective']}  ({run.get('detector') or '?'} detector)  "
        f"{len(saved)} saved, {len(failed)} failed{inc} in {run['duration'] / 60:.1f} min; "
        f"ended: {run.get('end_reason') or run.get('final_status') or '?'}",
    ]
    if run["prepare"]["duration"] is not None:
        lines.append(f"  Prepare Unshelve {run['prepare']['duration']:.1f} s")
    if saved:
        n = len(saved)
        lines.append(f"  mean saved cycle {sum(p['total'] for p in saved) / n:.1f} s over {n}")
        for key, label in PHASES:
            vals = [p["phases"][key] for p in saved if p["phases"].get(key) is not None]
            if vals:
                lines.append(f"    {label:<12} {sum(vals) / len(vals):6.1f} s")
        parts = [p["perception_parts"] for p in saved if p.get("perception_parts")]
        if parts:
            k = len(parts)
            lines.append("      before the pick: " + ", ".join(
                f"{name} {sum(pp[name] for pp in parts) / k:.1f} s" for name in ("moves", "detection", "planning")))
        hows = {}
        for p in saved:
            if p.get("plan"):
                hows.setdefault(p["plan"], []).append(p["total"])
        for how, totals in sorted(hows.items()):
            lines.append(f"    planned from {how}: {len(totals)} picks, mean {sum(totals) / len(totals):.1f} s")
    for p in failed + incomplete:
        why = (p.get("failure") or {}).get("category") or "stopped before the pick ended"
        note = f" ({p['note']})" if p.get("note") and p["note"] != why else ""
        lines.append(f"  pick #{p['index']} {p['product']}: {p['outcome']}, {why}{note}")
    if tried:
        nf = sum(1 for c in tried if c["outcome"] == "failed")
        lines.append(f"  planning: {nf} of {len(tried)} candidates did not plan")
        cats = {}
        for c in tried:
            if c["outcome"] == "failed":
                cats.setdefault(c["category"], []).append(c["product"])
        for cat, prods in sorted(cats.items(), key=lambda kv: -len(kv[1])):
            counts = {}
            for p in prods:
                counts[p] = counts.get(p, 0) + 1
            lines.append(f"    {len(prods):3d}  {cat}: " + ", ".join(f"{k} x{v}" for k, v in counts.items()))
    relabels = [c for c in run["candidates"] if c["outcome"] == "relabelled"]
    spot_skips = [c for c in run["candidates"] if c["category"].startswith("skipped: did not plan")]
    if relabels:
        lines.append(f"  relabelled by size: {len(relabels)} (" + ", ".join(
            f"{c['product']} as {c['category'].rsplit(' ', 1)[-1]}" for c in relabels[:6]) + ")")
    if spot_skips:
        lines.append(f"  skipped as known unreachable spots: {len(spot_skips)}")
    other_skips = {}
    for c in run["candidates"]:
        if c["outcome"] == "skipped" and (c["category"].startswith(("skipped at", "skipped: another", "deferred"))):
            other_skips.setdefault(c["category"], []).append(c["product"])
    for cat, prods in sorted(other_skips.items(), key=lambda kv: -len(kv[1])):
        counts = {}
        for p in prods:
            counts[p] = counts.get(p, 0) + 1
        lines.append(f"  {cat}: {len(prods)} (" + ", ".join(f"{k} x{v}" for k, v in counts.items()) + ")")
    if not run["bt_data"]:
        lines.append("  (no Behavior Tree status recorded: perception is not split into moves / detection)")
    if run["picks"] and not run["fjt_data"]:
        lines.append("  (no JTAC goal status recorded: Retreat holds the whole carry)")
    return lines
