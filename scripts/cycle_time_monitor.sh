#!/usr/bin/env bash
# Run cycle_time_monitor.py inside the running Runtime container from the host: it records every
# run of Order Fulfillment Demo (GPU) (or the Objectives given with --objective, or --any) for phase
# timing and failure reasons, printing each pick as it finishes. Passive: subscribes only.
# Long-running; Ctrl-C stops it. Restart it after every stack restart, since the container it runs
# in goes away. Arguments are passed through (e.g. --objective "Collect Unshelve Episodes").
# Runs land in ~/.local/share/moveit_pro/cycle_times (the same path on the host); plot them with
# python3 scripts/cycle_time_report.py --open
set -euo pipefail

CONTAINER="${CONTAINER:-moveit_pro-runtime-1}"

# -u by name so the files are the host user's; the DDS settings of the running objective server so
# the node joins the same graph.
exec docker exec -i -u "$(id -un)" "$CONTAINER" bash -c '
    source ~/.moveit-pro-bashrc >/dev/null 2>&1 || source /opt/ros/jazzy/setup.bash
    export $(tr "\0" "\n" < /proc/$(pgrep -f objective_server_node | head -1)/environ \
        | grep -E "^(CYCLONEDDS_|RMW_|ROS_DOMAIN|ROS_AUTOMATIC|MOVEIT_CONFIG_PACKAGE)" | grep -v "=$" | xargs)
    exec python3 -u ~/user_ws/scripts/cycle_time_monitor.py --exit-on-stdin-eof "$@"' \
    cycle_time_monitor "$@"
