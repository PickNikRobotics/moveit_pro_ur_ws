# Shopping List Demo

How to run the Shopping List demo. The IQ10 (`qc-ubuntu-pr`) is the backend, and the MoveIt Pro
Desktop App can run on any other computer. More detail and troubleshooting:
`computer_setup/iq10_shopping_list_demo.md`. That folder is gitignored, so the file is only on the
laptop and the IQ10.

## What runs where

Everything runs on the IQ10. The Desktop App computer runs only the app and an SSH tunnel.

| What | Where | Started by |
|---|---|---|
| MoveIt Pro stack (Runtime + drivers) | IQ10 | `moveit_pro run` |
| Shopping List server (saves orders, starts the demo on **Place order**) | IQ10, drivers container | the stack |
| Pane server (`127.0.0.1:8731`, loopback only) | IQ10, Runtime container | the stack |
| `sam3_npu_manual` (SAM3 on the NPU) | IQ10, own container | `iq10_demo_services.sh start` |
| `gs_npu_crop` (GraspScout server, `127.0.0.1:8770`) | IQ10, own container | `iq10_demo_services.sh start` |
| Monitors (`wristmon`, `ctmon`, `introspect` in tmux) | IQ10 | cron, automatically |
| Pane tunnel | the Desktop App computer | you, one command |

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
- An **SSH key** for `qc-ubuntu` on the IQ10. Add the computer's public key to
  `~qc-ubuntu/.ssh/authorized_keys` on the IQ10 once.

Then:

1. **Open the pane tunnel** and leave it open:
   ```bash
   # Linux / macOS (runs in the background)
   ssh -f -N -o ExitOnForwardFailure=yes -o ServerAliveInterval=30 \
       -L 127.0.0.1:8731:127.0.0.1:8731 qc-ubuntu@100.124.198.48

   # Windows PowerShell (keep the window open)
   ssh -N -o ServerAliveInterval=30 -L 127.0.0.1:8731:127.0.0.1:8731 qc-ubuntu@100.124.198.48
   ```
   Check: <http://127.0.0.1:8731/shopping_list.html> opens in a browser.
2. **Connect the Desktop App** to `100.124.198.48`.
3. **Open the pane:** pick **Shopping List** in a view's pane picker. If it is missing, add it
   under Add/Edit Custom View Panes with the URL `http://127.0.0.1:8731/shopping_list.html`.
4. Fill in the list (or press **Randomize Order**), then press **Place order**. When nothing else
   is running, this starts `Order Fulfillment Demo - Shopping List (IQ10)`. That Objective loops,
   so later orders start without pressing Run.

To close the tunnel: `pkill -f 127.0.0.1:8731:127.0.0.1:8731` (or close the PowerShell window).

The tunnel is needed because the pane server only listens on the IQ10's own loopback (it relays
robot control without a password). The Desktop App also only accepts pane URLs on its own host or
the backend's.

## When something is wrong

Run `~/moveit_pro_ur_ws/scripts/iq10_demo_services.sh` on the IQ10 first.

| Symptom | Fix |
|---|---|
| Pane is blank or "refused to connect" | The tunnel is down. Open it again. |
| Tunnel says `Address already in use` | Something on this computer already uses port 8731: an old tunnel or a local MoveIt Pro stack. Find it with `ss -ltnp \| grep 8731` and stop it. |
| Place order does nothing | Another Objective is already running, or the Shopping List server is down (restart the stack). If the button is greyed out, press **Reset order**. |
| The demo fails at GraspScout or port 8770 | Run `iq10_demo_services.sh start`. |
| `sam3_npu_manual` never says it is serving | The NPU is probably stuck. Reboot the IQ10. |
| An Objective edit has no effect | The looping Objective loaded the old tree. Stop it in the app, then press Place order again. |
| No wrist camera image | The `wristmon` monitor restarts the camera driver after a USB drop. Wait a minute. |

## Remember

- The IQ10 runs the swapped-in PR tree (`src/pr488_retail_objectives`), not this branch's
  `src/shelf_stocking`. Fixes made in this branch do not reach the IQ10 demo.
- The GraspScout server code (`~/graspscout_npu_crop`, `~/GraspScout_trial_pickspots_crop` on the
  IQ10) is not in git. Back it up before changing it.
- `iq10_demo_services.sh recreate` rebuilds both NPU containers from scratch. Use it only after a
  MoveIt Pro upgrade or if one of them was deleted. It has not been tested yet.
