#!/usr/bin/env bash
# Start the IQ10's host monitors, each in its own tmux session, if it is not already running:
#   wristmon  scripts/monitor_wrist_orbbec_driver.sh   log ~/wrist_orbbec_driver_monitor.log
#   ctmon     scripts/cycle_time_monitor.sh (the IQ10 order fulfillment favourites)
#                                                     log ~/cycle_time_monitor_iq10.log
#   introspect scripts/introspection_monitor.py (a row per pick of the Shopping List demo, from
#             ctmon's recordings)                     log ~/introspection_monitor.log
#   scenemon  scripts/monitor_scene_camera.sh, scene D415 only (SCENE_ONLY=1; wristmon has the
#             wrist camera)                           log ~/scene_camera_monitor.log
#             (not started while the scene camera is off; see below)
# Inside its session each monitor is restarted 5 s after it exits. Idempotent, so cron runs it
# at boot and every few minutes (a user crontab, because the user systemd instance is not
# reachable on this board; see computer_setup/qc_ubuntu_pr_2f85_hw_setup.md):
#   @reboot      $HOME/moveit_pro_ur_ws/scripts/iq10_monitors.sh
#   */2 * * * *  $HOME/moveit_pro_ur_ws/scripts/iq10_monitors.sh
# Attach with tmux attach -t <session> (Ctrl-b d leaves it running). To stop one for good, remove
# the crontab lines first, then tmux kill-session -t <session>.
set -uo pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export PATH="/usr/local/bin:/usr/bin:/bin:$PATH"

start() {
    local name=$1 cmd=$2
    tmux has-session -t "$name" 2>/dev/null && return 0
    tmux new-session -d -s "$name" \
        "cd '$WS' && while true; do $cmd; echo \"[\$(date '+%F %T')] $name exited; restarting in 5 s\"; sleep 5; done"
}

start wristmon "./scripts/monitor_wrist_orbbec_driver.sh 2>&1 | tee -a \"\$HOME/wrist_orbbec_driver_monitor.log\""
# The scene D415: when it drops off USB its RealSense node errors without end (about 30 GB of
# drivers-container log in an hour on 2026-12-08) until the node is relaunched on the camera's new
# device nodes, which this does. Scene camera only: wristmon looks after the wrist Orbbec.
# Not started while cameras.launch.xml leaves the scene camera off (launch_scene_camera, since
# 2026-12-08): it would relaunch a camera the stack does not run. Uncomment with that arg.
# start scenemon "SCENE_ONLY=1 ./scripts/monitor_scene_camera.sh 2>&1 | tee -a \"\$HOME/scene_camera_monitor.log\""
# The tmux terminal keeps the monitor's stdin open (it stops when its stdin closes).
start ctmon "./scripts/cycle_time_monitor.sh \
--objective 'Order Fulfillment Demo (IQ10, PR 488)' \
--objective 'Order Fulfillment Demo - Shopping List (IQ10)' \
--objective 'Order Fulfillment Demo (IQ10)' 2>&1 | tee -a \"\$HOME/cycle_time_monitor_iq10.log\""
# Reads ctmon's recordings. --since back-fills that day's orders once (state.json keeps it from
# writing an order twice); orders it sees start live get their commits, earlier ones "unknown".
start introspect "python3 -u ./scripts/introspection_monitor.py --since 2026-12-03 2>&1 | tee -a \"\$HOME/introspection_monitor.log\""
