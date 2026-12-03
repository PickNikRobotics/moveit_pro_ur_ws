# Introspection Monitor

## What it does, at a glance

[`scripts/introspection_monitor.py`](../scripts/introspection_monitor.py) keeps a running record of every order the Shopping List demo (`Order Fulfillment Demo - Shopping List (IQ10)` by default, `--objective` for another) works on. It appends to two CSV files in `~/.local/share/moveit_pro/introspection/`:

- `picks.csv`: one row per pick. It gives when the order started, the order id, the commits it ran on, the product, `success` / `failed` / `stopped`, how long the pick took, and why it failed. A product of the order that was never picked gets a row too, with result `not picked` and the reasons its candidates did not plan, along with the views they were tried from.
- `orders.csv`: one row per order. It gives `filled` / `partly filled` / `nothing picked`, what was and was not picked, how long the order took, and how it ended (filled, the demo gave up on the rest, or the Objective was cancelled).

`--export <file.csv>` writes the recorded picks as one CSV, each row carrying its order's result, duration and ending, and `--table` prints the same rows; both take `--since`, `--until`, `--result` and `--product` filters, read only the two CSVs and exit without watching. It runs on the host, standard library only, and reads the recordings that [`cycle_time_monitor.py`](cycle_time_monitor.md) already writes, so that monitor must be running too. `--once --since <time>` back-fills recorded orders and exits.

## Why this shape

- **It reads the cycle-time recordings instead of subscribing to ROS.** Those already hold every log line, pick record and objective status of the run, and `cycle_time_phases.py` already turns them into picks and failures. A second recorder would duplicate the DDS plumbing and could disagree with the cycle-time report. The cost is the dependency: with the cycle-time monitor stopped, nothing is recorded.
- **Orders, not runs.** The demo loops: one Objective run waits for an order, fills it and waits again, so one recording can hold several orders. The monitor splits a run on the demo's "filling order N" line and ends each order at the next "waiting for an order" (or the end of the run), then analyses each slice on its own, so a pick's duration never includes the wait for the next order.
- **Commits are captured when an order starts, with the uncommitted diff.** Most testing on the cell runs on uncommitted edits, so HEAD alone would make different runs look the same. Each commit field is HEAD plus a short hash of `git diff HEAD` and the number of changed files, for the workspace and for the objectives tree colcon builds (the one without a `COLCON_IGNORE`). An order first seen after the fact (a back-fill, or a monitor started late) records `unknown (recorded later)` rather than today's HEAD.
- **Reasons come from the log text, ranked by how often they appear.** The useful causes on this cell sit inside MTC errors and the tree's warnings: a collision pair on the straight-in, a free-space move that starts in collision, a joint at its limit, a product skipped at the image edge or as tipped, a carry that never planned. The monitor names those and counts repeats, so a candidate that failed the same way from every view reads as one reason, not ten lines.

## Notes and gotchas

- **The order's contents come from the active tree's `shopping_list.yaml`, read when the order starts.** On the IQ10 the installed copy is a symlink to a container path, so the monitor reads the source file under the active tree. A back-filled order cannot know what was ordered: it treats the products that were tried as the order, and when the demo gave up but every tried product was picked it says the rest is unknown.
- **It keys on the demo's log text.** "filling order", "waiting for an order", "could not find or reach the rest of the order" and the reason patterns at the top of the script follow the XML's messages and MoveIt's error wording. A reworded message silently drops a reason or merges two orders. The pick phases and outcomes come from `cycle_time_phases.py` and share its caveats (see [`cycle_time_monitor.md`](cycle_time_monitor.md)).
- **`stopped` is a pick the operator ended**, such as a product held with no carry planned and then the Objective cancelled after jogging. Its duration includes the jog.
- **`state.json` beside the CSVs remembers which orders were written,** so a restarted monitor does not write them twice. Delete it, and the CSVs, to start over.
