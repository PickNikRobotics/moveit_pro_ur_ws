# Shopping List Demo

How to run the Shopping List demo. The IQ10 (`qc-ubuntu-pr`) is the backend, and the MoveIt Pro
Desktop App can run on any other computer. More detail and troubleshooting:
`computer_setup/iq10_shopping_list_demo.md`. That folder is gitignored, so the file is only on the
laptop and the IQ10.

## What runs where

Everything runs on the IQ10. The Desktop App computer runs only the app.

| What | Where | Started by |
|---|---|---|
| MoveIt Pro stack (Runtime + drivers) | IQ10 | `moveit_pro run` |
| Shopping List server (saves orders, starts the demo on **Place order**) | IQ10, drivers container | the stack |
| Shopping List pane (`shopping_list.html`, served from the robot through the Desktop App) | IQ10, Runtime | the stack |
| Pane server for the other panes (`127.0.0.1:8731`, loopback only) | IQ10, Runtime container | the stack |
| `sam3_npu_manual` (SAM3 on the NPU) | IQ10, own container | `iq10_demo_services.sh start` |
| `gs_npu_crop` (GraspScout server, `127.0.0.1:8770`) | IQ10, own container | `iq10_demo_services.sh start` |
| Monitors (`wristmon`, `ctmon`, `introspect` in tmux) | IQ10 | cron, automatically |
| Pane tunnel (optional, only for the other `:8731` panes) | the Desktop App computer | you, one command |

**The two NPU containers do not come back after a reboot.** A stack restart leaves them running.

## 1. On the IQ10, after a power-on

```bash
ssh qc-ubuntu-pr        # or a terminal on the IQ10 itself

# Terminal 1: start the stack and leave it running (or run it in tmux)
moveit_pro run -c picknik_009_ur5e_2f85_hw_config -w ~/moveit_pro_ur_ws

# Terminal 2: start the NPU services and check everything
~/moveit_pro_ur_ws/scripts/iq10_demo_services.sh start
```

Every line should say `OK`. To check later: `~/moveit_pro_ur_ws/scripts/iq10_demo_services.sh`.

## 2. On the Desktop App computer

You need:

- The **MoveIt Pro Desktop App**, the same version as the IQ10 (`moveit_pro --version` there).
- **Tailscale** on the same tailnet. The IQ10 is `100.124.198.48`, listed in `tailscale status` as
  `iq10-fanuc`. On the office network it is `10.6.1.102` on 2026-12-04, but that address comes
  from DHCP and can change.

Then:

1. **Connect the Desktop App** to `100.124.198.48`.
2. **Open the pane:** pick **Shopping List** in a view's pane picker. The footer should say
   *connected through the Desktop App*. If the pane is missing, or is an old copy that points at
   `http://127.0.0.1:8731/shopping_list.html`, delete it and add it under Add/Edit Custom View
   Panes with:
   - URL `/api/packages/shelf_stocking_objectives/web/shopping_list.html`
   - **ROS access on** (without it the footer says it is waiting for the Desktop App's ROS bridge)
3. Fill in the list (or press **Randomize Order**), then press **Place order**. When nothing else
   is running, this starts `Order Fulfillment Demo - Shopping List (IQ10)`. That Objective loops,
   so later orders start without pressing Run.

While the demo waits for an order it looks at the shelf again every minute, and the pane shows
**Cache refreshing ...** while it does. The next order's first pick is planned from that look, so
it starts sooner. If you rearrange the shelf and want it seen now, press **Refresh cache**. To have
a look ready before the first order, start the Objective with Run before placing it. Started by
Place order, the first order looks for itself.

The pane talks to the robot through the Desktop App's own connection, so **Place order only
reaches the robot the app is connected to**. Before 2026-12-07 it went through an SSH tunnel to
`127.0.0.1:8731`, and an order once went to another cell's robot because the tunnel pointed there.

The other panes (Shelf Stocking App, Force Torque) still load from `127.0.0.1:8731` and need the
tunnel. The demo does not need them. To open it (needs an SSH key for `qc-ubuntu` on the IQ10):

```bash
ssh -f -N -o ExitOnForwardFailure=yes -o ServerAliveInterval=30 \
    -L 127.0.0.1:8731:127.0.0.1:8731 qc-ubuntu@100.124.198.48
```

Close it with `pkill -f 127.0.0.1:8731:127.0.0.1:8731`.

## When something is wrong

Run `~/moveit_pro_ur_ws/scripts/iq10_demo_services.sh` on the IQ10 first.

| Symptom | Fix |
|---|---|
| Footer says it is waiting for the Desktop App's ROS bridge | ROS access is off for the pane. Turn it on in Add/Edit Custom View Panes. |
| Pane is blank or "refused to connect" | It is an old copy on `127.0.0.1:8731`. Delete it and add it again (step 2). |
| Place order does nothing | Another Objective is already running, or the Shopping List server is down (restart the stack). If the button is greyed out, press **Reset order**. |
| The demo fails at GraspScout or port 8770 | Run `iq10_demo_services.sh start`. |
| `sam3_npu_manual` never says it is serving | The NPU is probably stuck. Reboot the IQ10. |
| An Objective edit has no effect | The looping Objective loaded the old tree. Stop it in the app, then press Place order again. |
| Refresh cache does nothing, or "Cache refreshing ..." never shows | The Shopping List server is older than the pane: restart the drivers. Or the demo is not running. |
| "Cache refresh failed" | No camera image or no GraspScout answer. The next order looks for itself. |
| No wrist camera image | The `wristmon` monitor restarts the camera driver after a USB drop. Wait a minute. |

## Remember

- The IQ10 runs the swapped-in PR tree (`src/pr488_retail_objectives`), not this branch's
  `src/shelf_stocking`. Fixes made in this branch do not reach the IQ10 demo.
- The GraspScout server code (`~/graspscout_npu_crop`, `~/GraspScout_trial_pickspots_crop` on the
  IQ10) is not in git. Back it up before changing it.
- `iq10_demo_services.sh recreate` rebuilds both NPU containers from scratch. Use it only after a
  MoveIt Pro upgrade or if one of them was deleted. It has not been tested yet.
