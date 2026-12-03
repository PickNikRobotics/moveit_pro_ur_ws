#!/usr/bin/env python3
"""Summarize and plot the runs cycle_time_monitor.py recorded.

Prints a per-run summary to the terminal and writes one self-contained HTML page with:
every pick as a stacked bar of its phases (Perception, Shelf Pick, Retreat, Move to Bag, Bag;
failed picks marked), the mean phases by product and by run, the cycle-time spread per product,
what Perception is made of (view moves, detection, planning), and why candidates did not plan and
picks failed, with the log lines behind each. Tables of the same numbers are under the charts.
With the objective server's BT file log on (enable_bt_file_logging), a Planning time section times
every motion plan and names the step it was for (cycle_time_btlog.py reads the .btlog).

Standard library only. The charts load Plotly from cdnjs, so the page needs a network connection
to draw them; the tables work without one.

  python3 scripts/cycle_time_report.py --open                 # every run, open in the browser
  python3 scripts/cycle_time_report.py --since 2026-11-24     # runs from that day on
  python3 scripts/cycle_time_report.py --last 3 --label 20261124_1403=gemini
  python3 scripts/cycle_time_report.py some_run.jsonl other_dir/
"""

import argparse
import datetime as dt
import glob
import html
import json
import os
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cycle_time_btlog as ctb  # noqa: E402
import cycle_time_phases as ctp  # noqa: E402

DEFAULT_DIR = "~/.local/share/moveit_pro/cycle_times"
DEFAULT_BTLOG_DIR = "~/.ros/log_moveit_pro/bt_logs"
PLOTLY = "https://cdnjs.cloudflare.com/ajax/libs/plotly.js/2.27.0/plotly.min.js"


def find_files(paths):
    files = []
    for p in paths:
        p = os.path.expanduser(p)
        if os.path.isdir(p):
            files.extend(glob.glob(os.path.join(p, "*.jsonl")))
        elif os.path.isfile(p):
            files.append(p)
        else:
            print(f"skipping {p}: not found", file=sys.stderr)
    return sorted(set(files))


def parse_since(text):
    for fmt in ("%Y-%m-%d", "%Y-%m-%dT%H:%M", "%Y-%m-%d %H:%M"):
        try:
            return dt.datetime.strptime(text, fmt).timestamp()
        except ValueError:
            pass
    raise SystemExit(f"--since: cannot read {text!r} (use YYYY-MM-DD or YYYY-MM-DDTHH:MM)")


def marks_path(args):
    first = os.path.expanduser((args.paths or [DEFAULT_DIR])[0])
    return os.path.join(first if os.path.isdir(first) else os.path.dirname(first) or ".", "marks.json")


def load_marks(args):
    """marks.json: {"<run file prefix>": {"<pick index>": "reason"}}; --mark adds to it."""
    path = marks_path(args)
    try:
        with open(path, encoding="utf-8") as f:
            marks = json.load(f)
    except (OSError, ValueError):
        marks = {}
    changed = False
    for m in args.mark or []:
        try:
            key, reason = m.split("=", 1)
            prefix, index = key.rsplit(":", 1)
            int(index)
        except ValueError:
            raise SystemExit(f"--mark {m!r}: use RUN_FILE_PREFIX:PICK=reason, e.g. 20261124_171032:4=\"soup labelled pringles\"")
        if reason.strip():
            marks.setdefault(prefix, {})[index] = reason.strip()
        else:
            marks.get(prefix, {}).pop(index, None)  # an empty reason removes the mark
        changed = True
    if changed:
        with open(path, "w", encoding="utf-8") as f:
            json.dump(marks, f, indent=2, sort_keys=True)
        print(f"marks saved to {path}")
    return marks


def apply_marks(run, marks):
    """A marked pick is a failure with the operator's reason, whatever the recording says."""
    stem = run["file"].rsplit(".", 1)[0]
    for prefix, picks in marks.items():
        if not stem.startswith(prefix):
            continue
        for p in run["picks"]:
            reason = picks.get(str(p["index"]))
            if not reason:
                continue
            stage = (p.get("failure") or {}).get("stage")
            if not stage:
                last = next((k for k in ("bagging_start", "arrived_at_bag", "bag_view", "retreat_start", "grasp",
                                         "pick_start") if k in p["markers"]), None)
                stage = ctp.STAGE_NAMES.get(last, last)
            p["recorded_outcome"] = p["outcome"]
            p["outcome"] = "failed"
            p["note"] = reason
            p["failure"] = {"stage": stage, "category": reason, "marked": True,
                            "messages": (p.get("failure") or {}).get("messages") or p.get("warnings", [])}


ACTIVE_S = 30.0  # a run file written to this recently may still be recording


def reset(args):
    """Move the recorded runs, marks and report into archive/<time>[_label]/, so new runs start clean."""
    import shutil
    import time
    first = os.path.expanduser((args.paths or [DEFAULT_DIR])[0])
    if not os.path.isdir(first):
        raise SystemExit(f"--reset: {first} is not a directory")
    stamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    label = "_" + "".join(ch if ch.isalnum() or ch in "-_" else "_" for ch in args.reset) if args.reset else ""
    dest = os.path.join(first, "archive", stamp + label)
    now, moved, kept = time.time(), [], []
    for name in sorted(os.listdir(first)):
        path = os.path.join(first, name)
        if not os.path.isfile(path):
            continue
        if name.endswith(".jsonl") and now - os.path.getmtime(path) < ACTIVE_S:
            kept.append(name)  # the monitor is still writing it
            continue
        if name.endswith(".jsonl") or name in ("marks.json", "cycle_time_report.html"):
            os.makedirs(dest, exist_ok=True)
            shutil.move(path, os.path.join(dest, name))
            moved.append(name)
    if moved:
        print(f"Archived {len(moved)} file(s) to {dest}:")
        for name in moved:
            print(f"  {name}")
        print(f"Plot them later with: python3 scripts/cycle_time_report.py {dest}")
    else:
        print("Nothing to archive.")
    for name in kept:
        print(f"Kept {name}: written to in the last {ACTIVE_S:.0f} s, so a run may still be recording into it.")


def attach_plans(run, btlog_dir):
    """Every plan in the run's .btlog(s), with the pick it fell in and the product it was for."""
    run["plans"], run["btlogs"] = [], []
    for path in ctb.find_btlogs(btlog_dir, run["start"], run["end"]):
        try:
            log = ctb.plans_from_btlog(path)
        except Exception as exc:  # a damaged file should not stop the report
            print(f"skipping {path}: {exc}", file=sys.stderr)
            continue
        run["btlogs"].append(log["file"])
        run["plans"].extend(pl for pl in log["plans"] if run["start"] - 5 <= pl["start"] <= run["end"] + 5)
    run["plans"].sort(key=lambda pl: pl["start"])
    for pl in run["plans"]:
        t = pl["start"]
        pick = next((pk for pk in run["picks"] if pk["start"] < t <= pk["end"]), None)
        pl["pick"] = pick["index"] if pick else None
        if pick and "pick_start" in pick["markers"] and t >= pick["start"] + pick["markers"]["pick_start"]:
            product = pick["product"] or ""
        else:
            cand = next((c for c in reversed(run["candidates"])
                         if c["t"] <= t <= (c.get("t_end") or c["t"]) + 0.5), None)
            product = cand["product"] if cand else ""
        pl["product"] = product


def plan_summary_lines(run):
    plans = [pl for pl in run.get("plans", []) if pl["duration"] is not None]
    if not plans:
        return ["  (no plan timings: no .btlog for this run; enable_bt_file_logging is off, or the stack "
                "has not been restarted since it was turned on)"]
    total = sum(pl["duration"] for pl in plans)
    lines = [f"  planning: {len(plans)} plans, {total:.1f} s in all; per step (median / slowest, n, failed):"]
    steps = {}
    for pl in plans:
        steps.setdefault((pl["group"], pl["step"], pl["kind"]), []).append(pl)
    for (group, step, kind), pls in sorted(steps.items(), key=lambda kv: -sum(x["duration"] for x in kv[1])):
        d = sorted(x["duration"] for x in pls)
        nf = sum(1 for x in pls if x["outcome"] == "failure")
        lines.append(f"    {d[len(d) // 2]:6.3f} / {d[-1]:6.3f} s  n={len(d):3d} failed={nf:3d}  "
                     f"{group}: {step} [{kind}]")
    return lines


def load(args):
    marks = load_marks(args)
    files = find_files(args.paths or [DEFAULT_DIR])
    labels = dict(lab.split("=", 1) for lab in args.label or [] if "=" in lab)
    runs = []
    for f in files:
        try:
            run = ctp.analyze(ctp.load_run(f))
        except Exception as exc:  # one bad file should not stop the report
            print(f"skipping {f}: {exc}", file=sys.stderr)
            continue
        run["file"] = os.path.basename(f)
        apply_marks(run, marks)
        attach_plans(run, args.btlog_dir)
        if args.since and run["start"] < args.since:
            continue
        if args.objective and args.objective.lower() not in (run["objective"] or "").lower():
            continue
        if not run["picks"] and not run["candidates"] and not args.all:
            continue
        stem = run["file"].rsplit(".", 1)[0]
        label = next((v for k, v in labels.items() if stem.startswith(k)), None)
        when = dt.datetime.fromtimestamp(run["start"]).strftime("%m-%d %H:%M")
        run["label"] = f"{when} {label}" if label else f"{when} {run.get('detector') or ''}".strip()
        runs.append(run)
    runs.sort(key=lambda r: r["start"])
    if args.last:
        runs = runs[-args.last:]
    return runs


def compact(run, rid):
    """The fields the page needs, with times made relative and messages trimmed."""
    def clip(m, n=400):
        return m if len(m) <= n else m[:n] + "…"

    return {
        "id": rid,
        "label": run["label"],
        "file": run["file"],
        "objective": run["objective"],
        "config": run.get("config"),
        "start": dt.datetime.fromtimestamp(run["start"]).strftime("%Y-%m-%d %H:%M:%S"),
        "duration": run["duration"],
        "detector": run.get("detector"),
        "final_status": run.get("final_status"),
        "end_reason": run.get("end_reason"),
        "last_errors": [clip(m) for m in run.get("last_errors", [])],
        "prepare": run["prepare"]["duration"],
        "bt_data": run["bt_data"],
        "fjt_data": run["fjt_data"],
        "picks": [{
            "index": p["index"], "run_no": p["run"], "product": p["product"] or "?",
            "detector": p["detector"], "mode": p["mode"], "outcome": p["outcome"],
            "time": dt.datetime.fromtimestamp(p["start"]).strftime("%H:%M:%S"),
            "total": p["total"], "phases": p["phases"], "parts": p["perception_parts"],
            "carry_unsplit": p["carry_unsplit"],
            "failure": p["failure"] and {**p["failure"], "messages": [clip(m) for m in p["failure"]["messages"]]},
            "note": p.get("note"), "recorded_outcome": p.get("recorded_outcome"),
            "warnings": [clip(m, 200) for m in p["warnings"]],
            "cand_tried": p["candidates_tried"], "cand_failed": p["candidates_failed"],
        } for p in run["picks"]],
        "candidates": [{
            "product": c["product"], "outcome": c["outcome"], "category": c["category"],
            "detail": clip(c.get("detail") or "", 240), "view": c.get("view"), "run_no": c.get("run"),
            "time": dt.datetime.fromtimestamp(c["t"]).strftime("%H:%M:%S"),
            "messages": [clip(m) for m in c.get("messages", [])[-4:]],
        } for c in run["candidates"]],
        "btlogs": run.get("btlogs", []),
        "plans": [{
            "time": dt.datetime.fromtimestamp(pl["start"]).strftime("%H:%M:%S.%f")[:-3],
            "duration": pl["duration"], "outcome": pl["outcome"], "kind": pl["kind"], "group": pl["group"],
            "step": pl["step"], "pick": pl.get("pick"), "product": pl.get("product") or "",
            "path": "/".join((pl["path"] or "").split("/")[3:]) or pl["path"],
        } for pl in run.get("plans", []) if pl["duration"] is not None],
    }


def write_html(runs, path):
    data = {
        "runs": [compact(r, i) for i, r in enumerate(runs)],
        "phases": ctp.PHASES,
        "parts": ctp.PERCEPTION_PARTS,
        "kinds": ctb.KIND_ORDER,
        "groups": ctb.GROUP_ORDER,
        "generated": dt.datetime.now().strftime("%Y-%m-%d %H:%M"),
    }
    payload = json.dumps(data).replace("</", "<\\/")
    with open(path, "w", encoding="utf-8") as f:
        f.write(PAGE.replace("__PLOTLY__", PLOTLY).replace("__DATA__", payload))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("paths", nargs="*", help=f"Run files or directories (default {DEFAULT_DIR}).")
    ap.add_argument("--since", type=parse_since, help="Only runs started at or after this (YYYY-MM-DD[THH:MM]).")
    ap.add_argument("--objective", help="Only runs whose Objective name contains this.")
    ap.add_argument("--last", type=int, help="Only the last N runs.")
    ap.add_argument("--label", action="append",
                    help="Name a run: FILE_PREFIX=text, e.g. 20261124_1403=gemini (repeatable).")
    ap.add_argument("--mark", action="append",
                    help="Mark a pick as failed with a reason, saved in marks.json for later reports: "
                         "RUN_FILE_PREFIX:PICK=reason, e.g. 20261124_171032:4=\"soup labelled pringles\". "
                         "An empty reason removes the mark.")
    ap.add_argument("--reset", nargs="?", const="", metavar="LABEL",
                    help="Start clean: move the recorded runs, marks.json and the report into "
                         "archive/<time>[_LABEL]/ under the run directory (nothing is deleted), then stop. "
                         "A run file written to in the last few seconds is left, as it may still be recording.")
    ap.add_argument("--all", action="store_true", help="Include runs that never got to a pick.")
    ap.add_argument("--btlog-dir", default=DEFAULT_BTLOG_DIR,
                    help=f"Where the objective server's .btlog files are, for timing every plan (default {DEFAULT_BTLOG_DIR}).")
    ap.add_argument("--out", help="HTML path (default cycle_time_report.html in the first directory).")
    ap.add_argument("--open", action="store_true", help="Open the page in the browser.")
    ap.add_argument("--quiet", action="store_true", help="No terminal summary.")
    args = ap.parse_args()

    if args.reset is not None:
        reset(args)
        return
    runs = load(args)
    if not runs:
        raise SystemExit("No recorded runs with picks found. Record some with scripts/cycle_time_monitor.sh.")
    if not args.quiet:
        for r in runs:
            print(f"[{r['label']}]  {r['file']}")
            print("\n".join(ctp.summary_lines(r)))
            print("\n".join(plan_summary_lines(r)))
            print()
    out = args.out
    if not out:
        first = os.path.expanduser((args.paths or [DEFAULT_DIR])[0])
        out = os.path.join(first if os.path.isdir(first) else os.path.dirname(first) or ".",
                           "cycle_time_report.html")
    write_html(runs, out)
    print(f"Report: {out}")
    if args.open:
        subprocess.Popen(["xdg-open", out], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


PAGE = r"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Cycle Times</title>
<style>
:root {
  color-scheme: light;
  --page: #f9f9f7; --surface: #fcfcfb; --ink: #0b0b0b; --ink-2: #52514e; --muted: #898781;
  --grid: #e1e0d9; --axis: #c3c2b7; --ring: rgba(11,11,11,0.10);
  --s1: #2a78d6; --s2: #eb6834; --s3: #1baf7a; --s4: #eda100; --s5: #e87ba4;
  --p1: #86b6ef; --p2: #2a78d6; --p3: #104281;
  --k1: #6250d6; --k2: #008300; --k3: #e87ba4; --k4: #898781; --k5: #52514e;
  --neutral: #52514e; --critical: #d03b3b; --good: #006300;
}
@media (prefers-color-scheme: dark) {
  :root:where(:not([data-theme="light"])) {
    color-scheme: dark;
    --page: #0d0d0d; --surface: #1a1a19; --ink: #f0efec; --ink-2: #c3c2b7; --muted: #898781;
    --grid: #2c2c2a; --axis: #383835; --ring: rgba(255,255,255,0.10);
    --s1: #3987e5; --s2: #d95926; --s3: #199e70; --s4: #c98500; --s5: #d55181;
    --p1: #9ec5f4; --p2: #3987e5; --p3: #184f95;
    --k1: #9085e9; --k2: #0ca30c; --k3: #d55181; --k4: #898781; --k5: #c3c2b7;
    --neutral: #898781; --critical: #d03b3b; --good: #0ca30c;
  }
}
:root[data-theme="dark"] {
  color-scheme: dark;
  --page: #0d0d0d; --surface: #1a1a19; --ink: #f0efec; --ink-2: #c3c2b7; --muted: #898781;
  --grid: #2c2c2a; --axis: #383835; --ring: rgba(255,255,255,0.10);
  --s1: #3987e5; --s2: #d95926; --s3: #199e70; --s4: #c98500; --s5: #d55181;
  --p1: #9ec5f4; --p2: #3987e5; --p3: #184f95;
  --k1: #9085e9; --k2: #0ca30c; --k3: #d55181; --k4: #898781; --k5: #c3c2b7;
  --neutral: #898781; --critical: #d03b3b; --good: #0ca30c;
}
* { box-sizing: border-box; }
body { margin: 0; background: var(--page); color: var(--ink);
  font: 14px/1.45 system-ui, -apple-system, "Segoe UI", sans-serif; }
main { max-width: 1200px; margin: 0 auto; padding: 24px 16px 64px; }
h1 { font-size: 22px; margin: 0 0 4px; font-weight: 600; }
h2 { font-size: 16px; margin: 0 0 2px; font-weight: 600; }
.sub { color: var(--ink-2); margin: 0 0 16px; }
.note { color: var(--muted); font-size: 12px; margin: 2px 0 8px; }
.card { background: var(--surface); border: 1px solid var(--ring); border-radius: 10px;
  padding: 16px; margin: 0 0 16px; overflow: hidden; }
.filters { display: flex; flex-wrap: wrap; gap: 8px; align-items: center; margin: 0 0 16px; }
.filters .lbl { color: var(--ink-2); margin-right: 4px; }
.chip { display: inline-flex; gap: 6px; align-items: center; border: 1px solid var(--ring);
  border-radius: 999px; padding: 3px 10px; background: var(--surface); cursor: pointer;
  color: var(--ink); font: inherit; }
.chip[aria-pressed="false"] { color: var(--muted); text-decoration: line-through; }
.tiles { display: grid; grid-template-columns: repeat(auto-fit, minmax(170px, 1fr)); gap: 12px;
  margin: 0 0 16px; }
.tile { background: var(--surface); border: 1px solid var(--ring); border-radius: 10px; padding: 12px 14px; }
.tile .k { color: var(--ink-2); font-size: 12px; }
.tile .v { font-size: 26px; font-weight: 600; font-variant-numeric: tabular-nums; }
.tile .d { color: var(--muted); font-size: 12px; }
.grid2 { display: grid; grid-template-columns: repeat(auto-fit, minmax(min(100%, 520px), 1fr)); gap: 16px; }
.grid2 .card { margin: 0; }
.wrap { overflow-x: auto; }
table { border-collapse: collapse; width: 100%; font-variant-numeric: tabular-nums; font-size: 13px; }
th, td { text-align: left; padding: 5px 8px; border-bottom: 1px solid var(--grid); vertical-align: top; }
th { color: var(--ink-2); font-weight: 600; white-space: nowrap; }
td.n, th.n { text-align: right; white-space: nowrap; }
.fail { color: var(--critical); font-weight: 600; }
.ok { color: var(--good); }
details summary { cursor: pointer; color: var(--ink-2); }
details pre { white-space: pre-wrap; font-size: 12px; color: var(--ink-2); margin: 4px 0; }
.offline { display: none; color: var(--critical); }
.empty { color: var(--muted); padding: 8px 0; }
h2.section { font-size: 19px; margin: 28px 0 4px; }
.kinds { margin: 6px 0 0; padding-left: 18px; color: var(--ink-2); font-size: 13px; }
.kinds li { margin: 2px 0; }
</style>
</head>
<body>
<main>
  <h1>Cycle Times</h1>
  <p class="sub" id="sub"></p>
  <p class="offline" id="offline">Plotly could not be loaded (no network?), so the charts are missing; the tables below are complete.</p>
  <div class="filters" id="filters"><span class="lbl">Runs</span></div>
  <div class="tiles" id="tiles"></div>

  <div class="card">
    <h2>Every pick</h2>
    <p class="note">One bar per pick, in order, split into its phases. &#x2715; marks a failed pick; hover for the product, detector and reason.</p>
    <div id="c-picks"></div>
  </div>

  <div class="grid2">
    <div class="card">
      <h2>Mean phase time by product</h2>
      <p class="note">Saved picks only.</p>
      <div id="c-product"></div>
    </div>
    <div class="card">
      <h2>Mean phase time by run</h2>
      <p class="note">Saved picks only. Prepare Unshelve runs once per run and is in the runs table.</p>
      <div id="c-run"></div>
    </div>
  </div>
  <div style="height:16px"></div>
  <div class="grid2">
    <div class="card">
      <h2>Cycle time by product</h2>
      <p class="note">Saved picks; each dot is one pick.</p>
      <div id="c-spread"></div>
    </div>
    <div class="card">
      <h2>Inside Perception</h2>
      <p class="note">Mean per product: moves to and between views, detection (wrist image, cloud, SAM3 and the detector), and the rest, mostly grasp planning. From the Behavior Tree status, which is sampled about twice a second.</p>
      <div id="c-perception"></div>
    </div>
  </div>
  <div style="height:16px"></div>
  <div class="grid2">
    <div class="card">
      <h2>Why candidates did not plan</h2>
      <p class="note">Every product Plan Shelf Pick tried and could not plan, by reason. Products skipped as not wanted are not counted.</p>
      <div id="c-planfail"></div>
    </div>
    <div class="card">
      <h2>Failed picks</h2>
      <p class="note">Picks that planned but failed: discarded by the loop, or marked by hand with <code>--mark</code>.</p>
      <div id="c-pickfail"></div>
    </div>
  </div>
  <div style="height:16px"></div>

  <h2 class="section" id="planning">Planning time</h2>
  <p class="sub" id="plans-sub">How long every motion plan took, and what it was for. Exact times from the objective server's Behavior Tree file log (.btlog).</p>
  <div class="card">
    <h2>What the planners are</h2>
    <ul class="kinds">
      <li><b>MTC task</b>: a whole move planned at once from stages, here IK for the grasp, a free-space Pro RRT move and the short straight moves around it, keeping the best of several solutions. The slowest kind, and slowest when it fails, because it tries every option before giving up.</li>
      <li><b>Cartesian path</b>: a straight line for the gripper, solved by IK point by point. Usually tens of milliseconds.</li>
      <li><b>Joint-space plan (Pro RRT)</b>: a free-space move to a saved waypoint's joint positions, inside <i>Move to Waypoint</i>.</li>
      <li><b>Collision check</b>: <i>ValidateTrajectory</i> checks an already planned path against the scene; no planning, but it costs time too.</li>
    </ul>
  </div>
  <div class="card">
    <h2>Every plan</h2>
    <p class="note">One mark per plan, on a log scale: each labelled step to the right is about three times as long. &#x2715; is a plan that failed. Hover for the product, pick and the node's place in the tree.</p>
    <div id="c-plans"></div>
  </div>
  <div class="grid2">
    <div class="card">
      <h2>Where planning time goes</h2>
      <p class="note">Total seconds per step, all selected runs; the number of plans in brackets.</p>
      <div id="c-plansteps"></div>
    </div>
    <div class="card">
      <h2>Planning time per pick</h2>
      <p class="note">Seconds spent planning in each pick, by planner, against the pick's cycle time.</p>
      <div id="c-planpicks"></div>
    </div>
  </div>
  <div style="height:16px"></div>
  <div class="card"><h2>Typical time per step</h2><p class="note">Sorted by total time; under a second in milliseconds.</p><div class="wrap" id="t-plansteps"></div></div>
  <div class="card"><h2>All plans</h2><details><summary id="t-plans-summary">Show every plan</summary><div class="wrap" id="t-plans"></div></details></div>
  <h2 class="section">Tables</h2>
  <div class="card"><h2>Planning by product</h2><p class="note">Candidates tried, planned and failed, per product and reason.</p><div class="wrap" id="t-planprod"></div></div>
  <div class="card"><h2>Candidates that did not plan</h2><div class="wrap" id="t-planfail"></div></div>
  <div class="card"><h2>Failed picks</h2><div class="wrap" id="t-pickfail"></div></div>
  <div class="card"><h2>Runs</h2><div class="wrap" id="t-runs"></div></div>
  <div class="card"><h2>All picks</h2><p class="note">Seconds. A dash is a phase the pick never reached. &dagger; the carry was not split (no controller goal data), so Retreat holds the whole carry.</p><div class="wrap" id="t-picks"></div></div>
</main>
<script id="data" type="application/json">__DATA__</script>
<script src="__PLOTLY__"></script>
<script>
(() => {
const D = JSON.parse(document.getElementById('data').textContent);
const PH = D.phases, PARTS = D.parts;
const on = new Set(D.runs.map(r => r.id));
const esc = s => String(s ?? '').replace(/[&<>"]/g, c => ({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;'}[c]));
const f1 = v => (v === null || v === undefined) ? '–' : (+v).toFixed(1);
const mean = a => a.length ? a.reduce((x, y) => x + y, 0) / a.length : null;
const median = a => { if (!a.length) return null; const s = [...a].sort((x, y) => x - y), m = s.length >> 1;
  return s.length % 2 ? s[m] : (s[m - 1] + s[m]) / 2; };
const css = n => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
const hasPlotly = () => typeof window.Plotly !== 'undefined';

document.getElementById('sub').textContent =
  `${D.runs.length} run(s) · ${D.runs[0]?.objective ?? ''}${D.runs.length > 1 ? ' and others' : ''} · generated ${D.generated}`;

const runs = () => D.runs.filter(r => on.has(r.id));
const picks = () => runs().flatMap(r => r.picks.map(p => ({...p, run: r})));
const cands = () => runs().flatMap(r => r.candidates.map(c => ({...c, run: r})));
const saved = () => picks().filter(p => p.outcome === 'saved');
const reason = p => p.failure ? `${p.failure.stage}: ${p.failure.category}` : '';
const isFailed = p => p.outcome !== 'saved' && p.outcome !== 'incomplete';

// ---- filters ----
const filt = document.getElementById('filters');
D.runs.forEach(r => {
  const b = document.createElement('button');
  b.className = 'chip'; b.setAttribute('aria-pressed', 'true');
  b.textContent = `${r.label} (${r.picks.filter(p => p.outcome === 'saved').length})`;
  b.title = r.file;
  b.onclick = () => { on.has(r.id) ? on.delete(r.id) : on.add(r.id);
    b.setAttribute('aria-pressed', on.has(r.id)); render(); };
  filt.appendChild(b);
});

function base(height, extra = {}) {
  const ink = css('--ink-2'), grid = css('--grid');
  return Object.assign({
    height, paper_bgcolor: css('--surface'), plot_bgcolor: css('--surface'),
    font: {family: 'system-ui, -apple-system, "Segoe UI", sans-serif', size: 12, color: ink},
    margin: {l: 10, r: 56, t: 36, b: 44}, barmode: 'stack', bargap: 0.3,
    hoverlabel: {bgcolor: css('--surface'), bordercolor: css('--axis'), font: {color: css('--ink')}},
    legend: {orientation: 'h', x: 0, y: 1, yanchor: 'bottom', traceorder: 'normal'},
    xaxis: {gridcolor: grid, zerolinecolor: css('--axis'), ticksuffix: ' s', automargin: true},
    yaxis: {gridcolor: 'rgba(0,0,0,0)', automargin: true, autorange: 'reversed'},
  }, extra);
}
const CONF = {displayModeBar: false, responsive: true};
const plot = (id, traces, layout) => {
  const el = document.getElementById(id);
  if (!hasPlotly()) return;
  if (!traces.length) { Plotly.purge(el); el.innerHTML = '<p class="empty">Nothing to show for the selected runs.</p>'; return; }
  el.innerHTML = ''; Plotly.react(el, traces, layout, CONF);
};
const phaseColor = i => css(`--s${i + 1}`);
const segLine = () => ({color: css('--surface'), width: 1.5});

function tiles() {
  const s = saved(), all = picks(), failed = all.filter(isFailed), incomplete = all.filter(p => p.outcome === 'incomplete');
  const tried = cands().filter(c => c.outcome !== 'skipped' && c.outcome !== 'relabelled'), nf = tried.filter(c => c.outcome === 'failed').length;
  const prep = runs().map(r => r.prepare).filter(v => v !== null);
  const t = [
    ['Picks saved', s.length, `${runs().length} run(s)`],
    ['Failed picks', failed.length, (all.length ? `${(100 * failed.length / all.length).toFixed(0)}% of picks` : '') + (incomplete.length ? ` \u00b7 ${incomplete.length} incomplete` : '')],
    ['Mean cycle', s.length ? f1(mean(s.map(p => p.total))) + ' s' : '–', s.length ? `median ${f1(median(s.map(p => p.total)))} s` : ''],
    ['Did not plan', nf, tried.length ? `of ${tried.length} candidates (${(100 * nf / tried.length).toFixed(0)}%)` : ''],
    ['Prepare Unshelve', prep.length ? f1(mean(prep)) + ' s' : '–', 'mean, once per run'],
  ];
  document.getElementById('tiles').innerHTML = t.map(([k, v, d]) =>
    `<div class="tile"><div class="k">${esc(k)}</div><div class="v">${esc(v)}</div><div class="d">${esc(d)}</div></div>`).join('');
}

function chartPicks() {
  const ps = picks();
  const multi = runs().length > 1;
  const y = ps.map(p => `${multi ? p.run.label + ' · ' : ''}#${p.index} ${p.product}`);
  const cd = ps.map(p => [p.product, p.detector ?? '', p.outcome, f1(p.total), reason(p), p.mode ?? '']);
  const traces = PH.map(([key, label], i) => ({
    type: 'bar', orientation: 'h', name: label, y, x: ps.map(p => p.phases[key] ?? 0),
    marker: {color: phaseColor(i), line: segLine()}, customdata: cd,
    hovertemplate: `<b>%{customdata[0]}</b> (%{customdata[1]}, %{customdata[5]} grasp)<br>${label}: %{x:.1f} s<br>total %{customdata[3]} s, %{customdata[2]}<br>%{customdata[4]}<extra></extra>`,
  }));
  const bad = ps.map((p, i) => [p, i]).filter(([p]) => p.outcome !== 'saved');
  if (bad.length) traces.push({
    type: 'scatter', mode: 'markers+text', name: 'failed / incomplete', showlegend: true,
    y: bad.map(([, i]) => y[i]), x: bad.map(([p]) => p.total),
    text: bad.map(([p]) => { const t = isFailed(p) ? (p.failure?.category ?? 'failed') : 'incomplete'; return '  ' + (t.length > 34 ? t.slice(0, 33) + '\u2026' : t); }), cliponaxis: false,
    textposition: 'middle right', textfont: {color: css('--critical'), size: 11},
    marker: {symbol: 'x-thin', size: 10, line: {width: 2, color: css('--critical')}, color: css('--critical')},
    customdata: bad.map(([p]) => [p.product, f1(p.total), (p.failure?.messages ?? []).slice(-1)[0] ?? '']),
    hovertemplate: '<b>%{customdata[0]}</b> failed after %{customdata[1]} s<br>%{customdata[2]}<extra></extra>',
  });
  plot('c-picks', traces, base(Math.max(200, 26 * ps.length + 100), {margin: {l: 10, r: 150, t: 36, b: 44},
    xaxis: {...base(0).xaxis, title: {text: 'seconds since the previous pick ended'}}}));
}

function meanBars(id, groups) {
  const keys = [...groups.keys()];
  const y = keys.map(k => `${k} (n=${groups.get(k).length})`);
  const traces = PH.map(([key, label], i) => {
    const x = keys.map(k => mean(groups.get(k).map(p => p.phases[key] ?? 0)));
    return {type: 'bar', orientation: 'h', name: label, y, x, marker: {color: phaseColor(i), line: segLine()},
      hovertemplate: `%{y}<br>${label}: %{x:.1f} s mean<extra></extra>`};
  });
  const totals = keys.map(k => mean(groups.get(k).map(p => p.total)));
  traces.push({type: 'scatter', mode: 'text', y, x: totals, text: totals.map(v => ' ' + f1(v) + ' s'),
    textposition: 'middle right', textfont: {color: css('--ink-2')}, showlegend: false, hoverinfo: 'skip', cliponaxis: false});
  plot(id, keys.length ? traces : [], base(Math.max(200, 34 * keys.length + 90)));
}
const groupBy = (arr, f) => { const m = new Map(); arr.forEach(x => { const k = f(x); if (!m.has(k)) m.set(k, []); m.get(k).push(x); }); return m; };

function chartSpread() {
  const g = groupBy(saved(), p => p.product);
  const traces = [...g.entries()].map(([prod, ps]) => ({
    type: 'box', name: prod, x: ps.map(p => p.total), orientation: 'h', boxpoints: 'all', jitter: 0.4, pointpos: 0,
    marker: {color: css('--neutral'), size: 7, opacity: 0.8}, line: {color: css('--neutral'), width: 1.5},
    fillcolor: 'rgba(0,0,0,0)', showlegend: false,
    customdata: ps.map(p => [p.run.label, p.index, p.detector ?? '']),
    hovertemplate: `<b>${esc(prod)}</b> %{x:.1f} s<br>%{customdata[0]} #%{customdata[1]} (%{customdata[2]})<extra></extra>`,
  }));
  plot('c-spread', traces, base(Math.max(200, 44 * traces.length + 70), {barmode: undefined}));
}

function chartPerception() {
  const ps = picks().filter(p => p.parts);
  const g = groupBy(ps, p => p.product), keys = [...g.keys()];
  const y = keys.map(k => `${k} (n=${g.get(k).length})`);
  const traces = PARTS.map(([key, label], i) => ({
    type: 'bar', orientation: 'h', name: label, y, x: keys.map(k => mean(g.get(k).map(p => p.parts[key]))),
    marker: {color: css(`--p${i + 1}`), line: segLine()},
    customdata: keys.map(k => [f1(mean(g.get(k).map(p => p.parts.detector))), f1(mean(g.get(k).map(p => p.parts.sam3))),
      f1(mean(g.get(k).map(p => p.parts.views)))]),
    hovertemplate: `%{y}<br>${label}: %{x:.1f} s mean<br>detector %{customdata[0]} s, SAM3 %{customdata[1]} s (in parallel), %{customdata[2]} view(s)<extra></extra>`,
  }));
  plot('c-perception', keys.length ? traces : [], base(Math.max(200, 34 * keys.length + 90)));
}

function countBars(id, counts, hover) {
  const e = [...counts.entries()].sort((a, b) => b[1].length - a[1].length);
  const traces = e.length ? [{
    type: 'bar', orientation: 'h', y: e.map(x => x[0]), x: e.map(x => x[1].length),
    marker: {color: css('--neutral')}, text: e.map(x => x[1].length), textposition: 'outside',
    textfont: {color: css('--ink-2')}, cliponaxis: false, showlegend: false,
    customdata: e.map(x => [hover(x[1])]), hovertemplate: '%{y}: %{x}<br>%{customdata[0]}<extra></extra>',
  }] : [];
  plot(id, traces, base(Math.max(160, 40 * e.length + 70), {xaxis: {...base(0).xaxis, ticksuffix: '', dtick: 1}}));
}
const byProduct = items => { const m = groupBy(items, x => x.product); return [...m.entries()].map(([k, v]) => `${k} ×${v.length}`).join(', '); };

function tables() {
  // planning by product
  const cs = cands().filter(c => c.outcome !== 'skipped' && c.outcome !== 'relabelled');
  const cats = [...new Set(cs.filter(c => c.outcome === 'failed').map(c => c.category))];
  const gp = groupBy(cs, c => c.product);
  let h = '<table><tr><th>Product</th><th class="n">Tried</th><th class="n">Planned</th><th class="n">Did not plan</th><th class="n">Rate</th>'
    + cats.map(c => `<th class="n">${esc(c)}</th>`).join('') + '</tr>';
  [...gp.entries()].sort((a, b) => b[1].length - a[1].length).forEach(([prod, l]) => {
    const nf = l.filter(c => c.outcome === 'failed').length;
    h += `<tr><td>${esc(prod)}</td><td class="n">${l.length}</td><td class="n">${l.filter(c => c.outcome === 'planned').length}</td>`
      + `<td class="n">${nf}</td><td class="n">${(100 * nf / l.length).toFixed(0)}%</td>`
      + cats.map(cat => `<td class="n">${l.filter(c => c.category === cat).length || ''}</td>`).join('') + '</tr>';
  });
  document.getElementById('t-planprod').innerHTML = cs.length ? h + '</table>' : '<p class="empty">No candidates recorded.</p>';

  const pf = cands().filter(c => c.outcome === 'failed');
  document.getElementById('t-planfail').innerHTML = pf.length ? '<table><tr><th>Time</th><th>Run</th><th>Product</th><th>View</th><th>Reason</th><th>Detail</th><th>Log</th></tr>'
    + pf.map(c => `<tr><td>${esc(c.time)}</td><td>${esc(c.run.label)}${c.run_no ? ' #' + c.run_no : ''}</td><td>${esc(c.product)}</td><td>${esc(c.view ?? '')}</td>`
      + `<td>${esc(c.category)}</td><td>${esc(c.detail)}</td><td>${c.messages.length ? `<details><summary>${c.messages.length} line(s)</summary><pre>${esc(c.messages.join('\n'))}</pre></details>` : ''}</td></tr>`).join('')
    + '</table>' : '<p class="empty">Every candidate planned.</p>';

  const fp = picks().filter(isFailed);
  document.getElementById('t-pickfail').innerHTML = fp.length ? '<table><tr><th>Time</th><th>Run</th><th>Product</th><th>Stage</th><th>Reason</th><th class="n">After</th><th>Log</th></tr>'
    + fp.map(p => `<tr><td>${esc(p.time)}</td><td>${esc(p.run.label)} #${p.index}</td><td>${esc(p.product)}</td><td>${esc(p.failure?.stage)}</td><td class="fail">${esc(p.failure?.category)}${p.failure?.marked ? ` <span class="note">(marked; recorded ${esc(p.recorded_outcome)})</span>` : ''}</td>`
      + `<td class="n">${f1(p.total)} s</td><td>${p.failure?.messages.length ? `<details><summary>${p.failure.messages.length} line(s)</summary><pre>${esc(p.failure.messages.join('\n'))}</pre></details>` : ''}</td></tr>`).join('')
    + '</table>' : '<p class="empty">No failed picks.</p>';

  document.getElementById('t-runs').innerHTML = '<table><tr><th>Run</th><th>Started</th><th>Objective</th><th>Detector</th><th class="n">Saved</th><th class="n">Failed</th><th class="n">Did not plan</th><th class="n">Prepare</th><th class="n">Mean cycle</th><th class="n">Length</th><th>Ended</th><th>File</th></tr>'
    + runs().map(r => { const s = r.picks.filter(p => p.outcome === 'saved');
      return `<tr><td>${esc(r.label)}</td><td>${esc(r.start)}</td><td>${esc(r.objective)}</td><td>${esc(r.detector ?? '')}</td>`
        + `<td class="n">${s.length}</td><td class="n">${r.picks.filter(isFailed).length}</td>`
        + `<td class="n">${r.candidates.filter(c => c.outcome === 'failed').length}</td><td class="n">${f1(r.prepare)}</td>`
        + `<td class="n">${f1(mean(s.map(p => p.total)))}</td><td class="n">${(r.duration / 60).toFixed(1)} min</td>`
        + `<td>${esc(r.end_reason ?? r.final_status ?? '')}${r.last_errors.length ? `<details><summary>errors</summary><pre>${esc(r.last_errors.join('\n'))}</pre></details>` : ''}</td><td>${esc(r.file)}</td></tr>`; }).join('') + '</table>';

  document.getElementById('t-picks').innerHTML = '<table><tr><th>Run</th><th>#</th><th>Time</th><th>Product</th><th>Detector</th><th>Grasp</th><th>Outcome</th>'
    + PH.map(([, l]) => `<th class="n">${esc(l)}</th>`).join('') + PARTS.map(([, l]) => `<th class="n">${esc(l)}</th>`).join('')
    + '<th class="n">Total</th><th class="n">Did not plan</th><th>Warnings</th></tr>'
    + picks().map(p => `<tr><td>${esc(p.run.label)}</td><td class="n">${p.index}</td><td>${esc(p.time)}</td><td>${esc(p.product)}</td><td>${esc(p.detector ?? '')}</td><td>${esc(p.mode ?? '')}</td>`
      + `<td class="${p.outcome === 'saved' ? 'ok' : 'fail'}">${esc(p.outcome)}</td>`
      + PH.map(([k]) => `<td class="n">${f1(p.phases[k])}${k === 'retreat' && p.carry_unsplit ? '&dagger;' : ''}</td>`).join('')
      + PARTS.map(([k]) => `<td class="n">${p.parts ? f1(p.parts[k]) : '–'}</td>`).join('')
      + `<td class="n">${f1(p.total)}</td><td class="n">${p.cand_failed || ''}</td><td>${p.warnings.length ? `<details><summary>${p.warnings.length}</summary><pre>${esc(p.warnings.join('\n'))}</pre></details>` : ''}</td></tr>`).join('') + '</table>';
}

// ---- planning ----
const plans = () => runs().flatMap(r => r.plans.map(pl => ({...pl, run: r})));
const KINDS = D.kinds, GROUPS = D.groups;
const kindColor = k => css(`--k${Math.min(KINDS.indexOf(k) + 1, 5)}`);
const stepKey = pl => `${pl.group}: ${pl.step}`;
const stepOrder = ps => [...new Set(ps.map(stepKey))].sort((a, b) => {
  const ga = GROUPS.indexOf(a.split(':')[0]), gb = GROUPS.indexOf(b.split(':')[0]);
  return ga !== gb ? ga - gb : a.localeCompare(b); });
const quant = (a, q) => { const s = [...a].sort((x, y) => x - y); return s.length ? s[Math.min(s.length - 1, Math.floor(q * s.length))] : null; };
const f3 = v => v === null || v === undefined ? '–' : (v < 1 ? `${Math.round(v * 1000)} ms` : `${(+v).toFixed(2)} s`);

function planCharts() {
  const ps = plans();
  const sub = document.getElementById('plans-sub');
  if (!ps.length) {
    sub.textContent = 'No plan timings for the selected runs: they have no .btlog. Turn on enable_bt_file_logging (ros_global_params in the 2F-85 hw config.yaml), restart the stack, and record a new run.';
    ['c-plans', 'c-plansteps', 'c-planpicks'].forEach(id => plot(id, [], base(120)));
    return;
  }
  const order = stepOrder(ps);
  const traces = [];
  KINDS.forEach(k => ['success', 'failure'].forEach(outcome => {
    const sel = ps.filter(pl => pl.kind === k && (outcome === 'failure' ? pl.outcome === 'failure' : pl.outcome !== 'failure'));
    if (!sel.length) return;
    traces.push({
      type: 'scatter', mode: 'markers', name: outcome === 'failure' ? `${k}, failed` : k, legendgroup: k,
      x: sel.map(pl => Math.max(pl.duration, 0.001)), y: sel.map(stepKey),
      marker: outcome === 'failure'
        ? {symbol: 'x-thin', size: 10, line: {width: 2, color: kindColor(k)}, color: kindColor(k)}
        : {symbol: 'circle', size: 8, color: kindColor(k), opacity: 0.85, line: {width: 1, color: css('--surface')}},
      customdata: sel.map(pl => [pl.product || '–', pl.pick ?? '–', pl.outcome, f3(pl.duration), pl.path, pl.run.label, pl.time]),
      hovertemplate: '<b>%{y}</b><br>%{customdata[3]}, %{customdata[2]}<br>product %{customdata[0]}, pick #%{customdata[1]} (%{customdata[5]}, %{customdata[6]})<br>%{customdata[4]}<extra>' + esc(k) + '</extra>',
    });
  }));
  plot('c-plans', traces, base(Math.max(260, 30 * order.length + 120), {
    xaxis: {...base(0).xaxis, type: 'log', title: {text: 'planning time (log scale)'}, ticksuffix: '',
            tickvals: [0.001, 0.003, 0.01, 0.03, 0.1, 0.3, 1, 3, 10, 30],
            ticktext: ['1 ms', '3 ms', '10 ms', '30 ms', '0.1 s', '0.3 s', '1 s', '3 s', '10 s', '30 s']},
    yaxis: {...base(0).yaxis, categoryorder: 'array', categoryarray: order}, margin: {l: 10, r: 20, t: 36, b: 50}}));

  const st = order.map(k => ps.filter(pl => stepKey(pl) === k));
  const totals = st.map(l => l.reduce((a, pl) => a + pl.duration, 0));
  const idx = order.map((_, i) => i).sort((a, b) => totals[b] - totals[a]);
  const y = idx.map(i => order[i]);
  const used = KINDS.filter(k => ps.some(pl => pl.kind === k));
  const tr2 = used.map(k => ({
    type: 'bar', orientation: 'h', name: k, y, x: idx.map(i => st[i].filter(pl => pl.kind === k).reduce((a, pl) => a + pl.duration, 0)),
    marker: {color: kindColor(k), line: segLine()}, hovertemplate: `%{y}<br>${esc(k)}: %{x:.1f} s in all<extra></extra>`}));
  tr2.push({type: 'scatter', mode: 'text', y, x: idx.map(i => totals[i]), text: idx.map(i => ` ${f3(totals[i])} (${st[i].length})`),
    textposition: 'middle right', textfont: {color: css('--ink-2')}, showlegend: false, hoverinfo: 'skip', cliponaxis: false});
  plot('c-plansteps', tr2, base(Math.max(220, 28 * y.length + 90), {margin: {l: 10, r: 90, t: 36, b: 44}}));

  const pk = picks().filter(p => ps.some(pl => pl.run === p.run && pl.pick === p.index));
  const yl = pk.map(p => `${runs().length > 1 ? p.run.label + ' · ' : ''}#${p.index} ${p.product}`);
  const tr3 = used.map(k => ({
    type: 'bar', orientation: 'h', name: k, y: yl,
    x: pk.map(p => ps.filter(pl => pl.run === p.run && pl.pick === p.index && pl.kind === k).reduce((a, pl) => a + pl.duration, 0)),
    marker: {color: kindColor(k), line: segLine()}, hovertemplate: `%{y}<br>${esc(k)}: %{x:.1f} s<extra></extra>`}));
  const sums = pk.map(p => ps.filter(pl => pl.run === p.run && pl.pick === p.index).reduce((a, pl) => a + pl.duration, 0));
  tr3.push({type: 'scatter', mode: 'text', y: yl, x: sums, text: pk.map((p, i) => ` ${f3(sums[i])} of ${f1(p.total)} s`),
    textposition: 'middle right', textfont: {color: css('--ink-2')}, showlegend: false, hoverinfo: 'skip', cliponaxis: false});
  plot('c-planpicks', tr3, base(Math.max(220, 26 * pk.length + 90), {margin: {l: 10, r: 110, t: 36, b: 44}}));
}

function planTables() {
  const ps = plans();
  const g = groupBy(ps, pl => `${stepKey(pl)}\u0000${pl.kind}`);
  const rows = [...g.entries()].map(([k, l]) => { const d = l.map(pl => pl.duration);
    return {step: k.split('\u0000')[0], kind: l[0].kind, n: l.length, nf: l.filter(pl => pl.outcome === 'failure').length,
            med: median(d), p90: quant(d, 0.9), max: Math.max(...d), min: Math.min(...d), sum: d.reduce((a, b) => a + b, 0)}; })
    .sort((a, b) => b.sum - a.sum);
  document.getElementById('t-plansteps').innerHTML = rows.length ? '<table><tr><th>Step</th><th>Planner</th><th class="n">Plans</th><th class="n">Failed</th><th class="n">Fastest</th><th class="n">Median</th><th class="n">p90</th><th class="n">Slowest</th><th class="n">Total</th></tr>'
    + rows.map(r => `<tr><td>${esc(r.step)}</td><td>${esc(r.kind)}</td><td class="n">${r.n}</td><td class="n">${r.nf || ''}</td><td class="n">${f3(r.min)}</td><td class="n">${f3(r.med)}</td><td class="n">${f3(r.p90)}</td><td class="n">${f3(r.max)}</td><td class="n">${f3(r.sum)}</td></tr>`).join('') + '</table>'
    : '<p class="empty">No plan timings for the selected runs.</p>';
  document.getElementById('t-plans-summary').textContent = `Show every plan (${ps.length})`;
  document.getElementById('t-plans').innerHTML = ps.length ? '<table><tr><th>Time</th><th>Run</th><th class="n">Pick</th><th>Product</th><th>Step</th><th>Planner</th><th>Outcome</th><th class="n">Time</th><th>Node</th></tr>'
    + ps.map(pl => `<tr><td>${esc(pl.time)}</td><td>${esc(pl.run.label)}</td><td class="n">${pl.pick ?? ''}</td><td>${esc(pl.product)}</td><td>${esc(stepKey(pl))}</td><td>${esc(pl.kind)}</td>`
      + `<td class="${pl.outcome === 'failure' ? 'fail' : ''}">${esc(pl.outcome)}</td><td class="n">${f3(pl.duration)}</td><td class="note">${esc(pl.path)}</td></tr>`).join('') + '</table>' : '';
}

function render() {
  tiles(); tables(); planTables();
  if (!hasPlotly()) { document.getElementById('offline').style.display = 'block'; return; }
  chartPicks();
  meanBars('c-product', groupBy(saved(), p => p.product));
  meanBars('c-run', groupBy(saved(), p => p.run.label));
  chartSpread(); chartPerception();
  countBars('c-planfail', groupBy(cands().filter(c => c.outcome === 'failed'), c => c.category), byProduct);
  countBars('c-pickfail', groupBy(picks().filter(isFailed), p => p.failure?.category ?? 'failed'), byProduct);
  planCharts();
}
render();
window.matchMedia('(prefers-color-scheme: dark)').addEventListener('change', render);
new MutationObserver(render).observe(document.documentElement, {attributes: true, attributeFilter: ['data-theme']});
})();
</script>
</body>
</html>
"""

if __name__ == "__main__":
    main()
