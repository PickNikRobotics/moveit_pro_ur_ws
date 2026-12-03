#!/usr/bin/env python3
"""Introspection Monitor: one row per pick of the Shopping List demo, with its result and why.

Runs on the host beside cycle_time_monitor.py, which records every run of the Objective into
~/.local/share/moveit_pro/cycle_times/. This script reads those recordings, splits each run into
the orders it filled ("Order Fulfillment Demo: filling order N."), and appends to two CSV files in
~/.local/share/moveit_pro/introspection/:

  picks.csv   one row per pick: when, which order, the commits, the product, success or not,
              how long it took, and, when it failed, why. A product of the order that was never
              picked gets a row too (result "not picked"), with the reasons its candidates did
              not plan.
  orders.csv  one row per order: result, items picked and not, duration, how the order ended.

The commits are captured when an order starts (the workspace and the active objectives tree,
each as HEAD plus a hash of the uncommitted diff, since most testing runs on uncommitted edits).
A run already recorded before the monitor started gets "unknown" commits.

Standard library only, plus scripts/cycle_time_phases.py. See design_docs/introspection_monitor.md.

  python3 scripts/introspection_monitor.py                 # watch, write rows as orders end
  python3 scripts/introspection_monitor.py --since 2026-12-03T19:00 --once   # back-fill, exit
  python3 scripts/introspection_monitor.py --export picks_today.csv --since 2026-12-03
  python3 scripts/introspection_monitor.py --table --result failed --product mustard
"""

import argparse
import csv
import datetime
import glob
import hashlib
import json
import os
import re
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cycle_time_phases as ctp  # noqa: E402

WORKSPACE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_OBJECTIVE = "Order Fulfillment Demo - Shopping List (IQ10)"
DEFAULT_RUNS = os.path.expanduser("~/.local/share/moveit_pro/cycle_times")
DEFAULT_OUT = os.path.expanduser("~/.local/share/moveit_pro/introspection")
TREES = ("src/pr488_retail_objectives", "src/shelf_stocking")

RE_FILLING = re.compile(r"Order Fulfillment Demo: filling order (\d+)\.")
RE_WAITING = re.compile(r"Order Fulfillment Demo: waiting for an order")
RE_ORDER_GAVE_UP = re.compile(r"Order Fulfillment Demo: could not find or reach the rest of the order")
RE_HOLDING = re.compile(r"holding (\S+) but no carry to the bag planned")
RE_JOINT_LIMIT = re.compile(r"Joint (\S+) is at a position limit")
RE_START_INVALID = re.compile(r"initial joint positions are not valid: found an environment collision "
                              r"involving the bodies '([^']+?) <-> ([^']+?)'")
RE_COLLIDES = re.compile(r"collisions detected between '([^']+)' and '([^']+)'")
RE_NO_IK = re.compile(r"IK did not find an acceptable solution|pose IK \(0/")
RE_EDGE = re.compile(r"skipped, its point is at \S+ across the image")
RE_TIPPED = re.compile(r"looks lower than its catalog height")
RE_STACKED = re.compile(r"skipped, another product is stacked on it")
RE_NO_WAY_OUT = re.compile(r"the approach planned, but no straight way out")
RE_CHECK_FAILED = re.compile(r"does not match the fresh image|its mask is disturbed")
RE_CROWDED = re.compile(r"tried later(?: before perception)?, a (\S+) (?:stands \S+ m along the rack|is \S+ across the image) from it")

PICK_FIELDS = ["order_time", "order_id", "workspace_commit", "tree_commit", "pick", "product", "result",
               "duration_s", "reason", "note", "run_file"]
ORDER_FIELDS = ["order_time", "order_id", "workspace_commit", "tree_commit", "result", "picked", "not_picked",
                "duration_s", "ended", "note", "run_file"]


def git_state(path):
    """HEAD and a short hash of the uncommitted diff, e.g. 0038736+dirty:3f9a1c (12 files)."""
    try:
        head = subprocess.run(["git", "-C", path, "rev-parse", "--short", "HEAD"], capture_output=True,
                              text=True, timeout=10).stdout.strip()
        if not head:
            return "no git"
        diff = subprocess.run(["git", "-C", path, "diff", "HEAD"], capture_output=True, timeout=20).stdout
        files = subprocess.run(["git", "-C", path, "status", "--porcelain", "-uno"], capture_output=True,
                               text=True, timeout=10).stdout.splitlines()
        if not files:
            return head
        return f"{head}+dirty:{hashlib.sha1(diff).hexdigest()[:6]} ({len(files)} files)"
    except (OSError, subprocess.SubprocessError):
        return "unknown"


def active_tree():
    """The objectives tree colcon builds: the one without a COLCON_IGNORE."""
    for rel in TREES:
        d = os.path.join(WORKSPACE, rel)
        if os.path.isdir(d) and not os.path.exists(os.path.join(d, "COLCON_IGNORE")):
            return d
    return None


def commits_now():
    tree = active_tree()
    return {"workspace_commit": git_state(WORKSPACE),
            "tree_commit": (os.path.basename(tree) + " " + git_state(tree)) if tree else "none"}


def read_shopping_list():
    """(order_id, {product: quantity}) from the active tree's shopping_list.yaml, or (None, {})."""
    tree = active_tree()
    if not tree:
        return None, {}
    path = os.path.join(tree, "src/shelf_stocking_objectives/config/shopping_list.yaml")
    try:
        lines = open(path).read().splitlines()
    except OSError:
        return None, {}
    order_id, order, section = None, {}, None
    for line in lines:  # flat two-level YAML; no PyYAML on the host
        if m := re.match(r"^order_id:\s*(\d+)", line):
            order_id = int(m.group(1))
        elif m := re.match(r"^(\w+):\s*$", line):
            section = m.group(1)
        elif section == "order" and (m := re.match(r"^\s+(\w+):\s*(\d+)", line)):
            if int(m.group(2)) > 0:
                order[m.group(1)] = int(m.group(2))
    return order_id, order


def reasons(texts):
    """The distinct, most telling reasons in a list of log texts, most frequent first."""
    found = {}

    def add(r):
        found[r] = found.get(r, 0) + 1

    for t in texts:
        if m := RE_HOLDING.search(t):
            add(f"held the {m.group(1)} but no carry to the bag planned")
        for m in RE_JOINT_LIMIT.finditer(t):
            add(f"{m.group(1)} at its position limit")
        for m in RE_START_INVALID.finditer(t):
            add(f"free-space move starts in collision: {m.group(1)} ↔ {m.group(2)}")
        for m in RE_COLLIDES.finditer(t):
            add(f"collision {m.group(1)} ↔ {m.group(2)}")
        if RE_EDGE.search(t):
            add("skipped at the image edge")
        if RE_TIPPED.search(t):
            add("looked tipped over")
        if RE_STACKED.search(t):
            add("another product stacked on it")
        if RE_NO_WAY_OUT.search(t):
            add("no straight way out of the shelf")
        if m := RE_CROWDED.search(t):
            add(f"deferred: a {m.group(1)} inside the fingers' reach")
        if RE_CHECK_FAILED.search(t):
            add("fresh image did not match the plan")
        if RE_NO_IK.search(t) and not RE_JOINT_LIMIT.search(t):
            add("no IK")
    ranked = sorted(found.items(), key=lambda kv: -kv[1])
    return "; ".join(f"{r} (x{n})" if n > 1 else r for r, n in ranked[:4])


def local(t):
    return datetime.datetime.fromtimestamp(t).astimezone().strftime("%Y-%m-%d %H:%M:%S %Z")


def split_orders(events):
    """[(order_id, start, end, ended_how, finished)] for one run's events."""
    logs = [e for e in events if e["src"] == "log"]
    obj = [e for e in events if e["src"] == "objective"]
    end_ev = next((e for e in reversed(events) if e["src"] == "end"), None)
    final = next((e for e in reversed(obj) if e.get("status") not in (None, "Running")), None)
    orders = []
    for i, e in enumerate(logs):
        m = RE_FILLING.search(e.get("text", ""))
        if not m:
            continue
        start, end, how = e["t"], None, None
        for f in logs[i + 1:]:
            text = f.get("text", "")
            if RE_FILLING.search(text):
                end, how = f["t"], "next order started"
                break
            if RE_ORDER_GAVE_UP.search(text):
                how = "could not find or reach the rest of the order"
            if RE_WAITING.search(text):
                end, how = f["t"], how or "order filled"
                break
        if end is None and (final or end_ev):
            end = (final or end_ev)["t"]
            how = how or f"objective {(final or {}).get('status') or (end_ev or {}).get('reason', 'ended')}"
        orders.append((int(m.group(1)), start, end, how, end is not None))
    return orders


def analyse_order(events, start, end):
    meta = [e for e in events if e["src"] == "meta"]
    sl = meta + [e for e in events if e["src"] != "meta" and start <= e["t"] <= end]
    return ctp.analyze(sl), [e for e in sl if e["src"] == "log"]


def order_rows(run_file, events, order_id, start, end, how, commits, ordered):
    run, logs = analyse_order(events, start, end)
    base = {"order_time": local(start), "order_id": order_id, **commits, "run_file": run_file}
    rows, saved = [], {}
    for p in run["picks"]:
        ok = p["outcome"] == "saved"
        if ok:
            saved[p["product"]] = saved.get(p["product"], 0) + 1
        reason = ""
        if not ok:
            texts = [ctp.split_log(e.get("text", ""))[1] for e in logs
                     if p["start"] <= e["t"] <= p["end"] + 1.0 and e.get("level") in (ctp.LOG_ERROR, ctp.LOG_WARN)]
            why = reasons(texts)
            f = p.get("failure") or {}
            reason = "; ".join(x for x in (f.get("category"), f"at {f['stage']}" if f.get("stage") else "", why) if x)
        rows.append({**base, "pick": p["index"], "product": p["product"],
                     "result": "success" if ok else ("stopped" if p["outcome"] == "incomplete" else "failed"),
                     "duration_s": f"{p['total']:.1f}", "reason": reason})
    # Products of the order that were never picked, with why their candidates did not get there.
    wanted = dict(ordered)
    if not wanted:  # back-fill: what was tried stands in for the order
        for c in run["candidates"]:
            if c["outcome"] != "skipped" or not c["category"].startswith("not wanted"):
                wanted.setdefault(c["product"], 1)
    picked_attempts = {p["product"] for p in run["picks"]}
    missing = {k: v - saved.get(k, 0) for k, v in wanted.items() if v - saved.get(k, 0) > 0}
    for product, n in missing.items():
        if product in picked_attempts and not ordered:
            continue  # back-fill: an attempted product already has its failed pick row
        cands = [c for c in run["candidates"] if c["product"] == product]
        texts = []
        for c in cands:
            texts += [ctp.split_log(e.get("text", ""))[1] for e in logs if c["t"] <= e["t"] <= c["t_end"]]
        views = sorted({c.get("view") or "first view" for c in cands})
        why = reasons(texts) or ("not seen by the detector" if not cands else
                                 "; ".join(sorted({c["category"] for c in cands if c.get("category")})))
        rows.append({**base, "pick": "", "product": product if n == 1 else f"{product} x{n}",
                     "result": "not picked", "duration_s": "",
                     "reason": f"{why} (tried from {', '.join(views)})" if cands else why})
    picked_n = sum(saved.values())
    missing_n = sum(missing.values())
    gave_up = how and how.startswith("could not find")
    result = ("filled" if not missing_n and picked_n and not gave_up else "partly filled" if picked_n
              else "nothing picked")
    not_picked = ", ".join(f"{k} x{v}" for k, v in missing.items())
    if gave_up and not missing_n:
        not_picked = "unknown (order contents not recorded)"
    order = {**base, "result": result,
             "picked": ", ".join(f"{k} x{v}" for k, v in saved.items()) or "-",
             "not_picked": not_picked or "-",
             "duration_s": f"{end - start:.1f}", "ended": how}
    return rows, order


def read_csv(path):
    try:
        with open(path, newline="") as fh:
            return list(csv.DictReader(fh))
    except OSError:
        return []


def write_csv(path, fields, rows):
    with open(path + ".tmp", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=fields, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)
    os.replace(path + ".tmp", path)


def append(path, fields, rows):
    if os.path.exists(path):
        with open(path, newline="") as fh:
            header = next(csv.reader(fh), [])
        if header != fields:  # an older file without the note column: rewrite it with the new header
            write_csv(path, fields, read_csv(path))
    new = not os.path.exists(path)
    with open(path, "a", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=fields)
        if new:
            w.writeheader()
        w.writerows(rows)


EXPORT_FIELDS = ["order_time", "order_id", "order_result", "order_duration_s", "order_ended", "order_note", "pick",
                  "product", "result", "duration_s", "reason", "note", "workspace_commit", "tree_commit", "run_file"]


def apply_notes(out_dir, new_notes=()):
    """Store operator notes ("69=text", "69:5=failed: text") in notes.json and write them into the CSVs.

    A pick note that starts with failed: / success: / stopped: also sets that pick's result, and its text
    leads the reason (the monitor's own reason follows it). Re-applying a note changes nothing.
    """
    path = os.path.join(out_dir, "notes.json")
    try:
        notes = json.load(open(path))
    except (OSError, ValueError):
        notes = {}
    for n in new_notes:
        key, _, text = n.partition("=")
        if not key.strip() or not text.strip():
            sys.exit(f"--note wants ORDER[:PICK]=text, got {n!r}")
        notes[key.strip()] = text.strip()
    with open(path + ".tmp", "w") as fh:
        json.dump(notes, fh, indent=1)
    os.replace(path + ".tmp", path)
    picks_path, orders_path = os.path.join(out_dir, "picks.csv"), os.path.join(out_dir, "orders.csv")
    picks, orders = read_csv(picks_path), read_csv(orders_path)
    for r in picks:
        text = notes.get(f"{r['order_id']}:{r['pick']}") if r.get("pick") else None
        if not text or r.get("note") == text:
            continue
        m = re.match(r"^(failed|success|stopped):\s*(.*)$", text, re.S)
        if m:
            r["result"] = m.group(1)
            r["reason"] = "operator: " + m.group(2) + (f" | monitor: {r['reason']}" if r.get("reason") else "")
        r["note"] = text
    for o in orders:
        text = notes.get(str(o["order_id"]))
        if text:
            o["note"] = text
    if picks:
        write_csv(picks_path, PICK_FIELDS, picks)
    if orders:
        write_csv(orders_path, ORDER_FIELDS, orders)
    return notes


def load_export_rows(out_dir, since=None, until=None, result=None, product=None):
    """picks.csv rows joined with their order's row, filtered; the same rows --export and --table show."""
    def read(name):
        try:
            with open(os.path.join(out_dir, name), newline="") as fh:
                return list(csv.DictReader(fh))
        except OSError:
            return []

    orders = {(o["run_file"], o["order_id"]): o for o in read("orders.csv")}
    rows = []
    for p in read("picks.csv"):
        when = p["order_time"][:19]  # "YYYY-MM-DD HH:MM:SS", sortable as text
        if since and when < since.replace("T", " "):
            continue
        if until and when >= until.replace("T", " "):
            continue
        if result and p["result"] != result:
            continue
        if product and not p["product"].startswith(product):
            continue
        o = orders.get((p["run_file"], p["order_id"]), {})
        rows.append({**{k: p.get(k, "") for k in EXPORT_FIELDS},
                     "order_result": o.get("result", ""), "order_duration_s": o.get("duration_s", ""),
                     "order_ended": o.get("ended", ""), "order_note": o.get("note", "")})
    return rows


def export(rows, path):
    fh = sys.stdout if path == "-" else open(path, "w", newline="")
    w = csv.DictWriter(fh, fieldnames=EXPORT_FIELDS)
    w.writeheader()
    w.writerows(rows)
    if fh is not sys.stdout:
        fh.close()
        print(f"{len(rows)} rows written to {path}", file=sys.stderr)


def table(rows):
    ok = sum(r["result"] == "success" for r in rows)
    print(f"{len(rows)} rows: {ok} successful picks, {len(rows) - ok} failed, stopped or not picked")
    for r in rows:
        print(f"{r['order_time'][:19]}  order {r['order_id']:>3}  {r['pick'] or '-':>2} {r['product']:<12} "
              f"{r['result']:<10} {r['duration_s'] or '':>6}  {r['reason']}")
        if r.get("order_note") and r is next(x for x in rows if x["order_id"] == r["order_id"]):
            print(f"{'':>34}order note: {r['order_note']}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--objective", default=DEFAULT_OBJECTIVE)
    ap.add_argument("--runs", default=DEFAULT_RUNS, help="cycle_time_monitor.py's run directory")
    ap.add_argument("--out", default=DEFAULT_OUT)
    ap.add_argument("--since", help="orders that started at or after this (YYYY-MM-DD[THH:MM]): back-fill "
                    "when watching, filter with --export / --table")
    ap.add_argument("--once", action="store_true", help="write what has finished, then exit")
    ap.add_argument("--period", type=float, default=5.0)
    ap.add_argument("--export", metavar="PATH", help="write the recorded picks, each with its order's result, "
                    "to one CSV file (- for stdout) and exit; does not watch")
    ap.add_argument("--table", action="store_true", help="print the recorded picks and exit; does not watch")
    ap.add_argument("--until", help="with --export / --table: orders that started before this")
    ap.add_argument("--result", choices=["success", "failed", "stopped", "not picked"],
                    help="with --export / --table: only rows with this result")
    ap.add_argument("--product", help="with --export / --table: only this product")
    ap.add_argument("--note", action="append", metavar="ORDER[:PICK]=TEXT",
                    help="record what the operator saw, e.g. '69:5=failed: grasped nothing in front of the row' "
                    "(failed:/success:/stopped: also sets the pick's result) or '69=knocked over the jellos'; "
                    "kept in notes.json and written into the CSVs, then exits")
    a = ap.parse_args()
    if a.note:
        apply_notes(a.out, a.note)
        print(f"notes recorded in {a.out}/notes.json and written into picks.csv / orders.csv")
        if not (a.export or a.table):
            return
    if a.export or a.table:
        rows = load_export_rows(a.out, a.since, a.until, a.result, a.product)
        if a.export:
            export(rows, a.export)
        if a.table:
            table(rows)
        return
    os.makedirs(a.out, exist_ok=True)
    state_path = os.path.join(a.out, "state.json")
    try:
        state = json.load(open(state_path))
    except (OSError, ValueError):
        state = {"written": [], "seen": {}}
    since = datetime.datetime.fromisoformat(a.since).timestamp() if a.since else time.time()
    sizes = {}
    print(f"Introspection Monitor: watching '{a.objective}' runs in {a.runs}; rows go to {a.out}", flush=True)
    while True:
        for path in sorted(glob.glob(os.path.join(a.runs, "*.jsonl"))):
            name = os.path.basename(path)
            size = os.path.getsize(path)
            if sizes.get(name) == size or os.path.getmtime(path) < since:
                continue
            sizes[name] = size
            events = ctp.load_run(path)
            meta = next((e for e in events if e["src"] == "meta"), {})
            if meta.get("objective") != a.objective:
                continue
            for order_id, start, end, how, finished in split_orders(events):
                key = f"{name}:{order_id}"
                if start < since or key in state["written"]:
                    continue
                if key not in state["seen"]:  # first sight: the commits and the order as they are now
                    live = time.time() - start < 120
                    sl_id, sl_order = read_shopping_list() if live else (None, {})
                    state["seen"][key] = {
                        **(commits_now() if live else {"workspace_commit": "unknown (recorded later)",
                                                       "tree_commit": "unknown (recorded later)"}),
                        "ordered": sl_order if sl_id == order_id else {}}
                    print(f"order {order_id} started {local(start)}: {state['seen'][key]}", flush=True)
                if not finished:
                    continue
                seen = state["seen"][key]
                commits = {k: seen[k] for k in ("workspace_commit", "tree_commit")}
                rows, order = order_rows(name, events, order_id, start, end, how, commits, seen["ordered"])
                append(os.path.join(a.out, "picks.csv"), PICK_FIELDS, rows)
                append(os.path.join(a.out, "orders.csv"), ORDER_FIELDS, [order])
                if os.path.exists(os.path.join(a.out, "notes.json")):
                    apply_notes(a.out)
                state["written"].append(key)
                print(f"order {order_id} ({local(start)}): {order['result']}; picked {order['picked']}; "
                      f"not picked {order['not_picked']}; {order['ended']}", flush=True)
                for r in rows:
                    print(f"   {r['pick'] or '-':>2} {r['product']:<12} {r['result']:<10} "
                          f"{r['duration_s'] or '':>6}  {r['reason']}", flush=True)
            with open(state_path + ".tmp", "w") as fh:
                json.dump(state, fh)
            os.replace(state_path + ".tmp", state_path)
        if a.once:
            return
        time.sleep(a.period)


if __name__ == "__main__":
    main()
