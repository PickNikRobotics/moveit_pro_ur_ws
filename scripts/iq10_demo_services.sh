#!/usr/bin/env bash
# Check and start the IQ10's (qc-ubuntu-pr) Shopping List demo services. Run it ON THE IQ10.
#
#   ./scripts/iq10_demo_services.sh            status: one line per service, exit 1 if any is down
#   ./scripts/iq10_demo_services.sh start      start the two NPU containers if they are stopped,
#                                              wait until they serve, then print the status
#   ./scripts/iq10_demo_services.sh recreate   remove and recreate both NPU containers (only after
#                                              a MoveIt Pro upgrade, or if one was deleted)
#
# The NPU containers are not part of `moveit_pro run` and do not come back after a reboot:
#   sam3_npu_manual  SAM3 + GraspScout's matcher on the NPU (/sam3_npu/segment_text, /embed_crops)
#   gs_npu_crop      the GraspScout trial server, 127.0.0.1:8770 (uses sam3_npu_manual)
# Both keep running across stack restarts. The MoveIt Pro stack itself (with the Shopping List
# server in drivers and the pane server on 127.0.0.1:8731 in the Runtime) is started with
# `moveit_pro run`; this script only checks it. See computer_setup/iq10_shopping_list_demo.md.
set -uo pipefail

SAM3=sam3_npu_manual
GS=gs_npu_crop
WS=${WS:-$HOME/moveit_pro_ur_ws}
SAM3_NPU_DIR=${SAM3_NPU_DIR:-$HOME/sam3_npu}
GS_DIR=${GS_DIR:-$HOME/graspscout_npu_crop}
GS_MODELS=${GS_MODELS:-$HOME/graspscout_npu_eval/models}
ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-174}

running() { [ "$(docker inspect -f '{{.State.Running}}' "$1" 2>/dev/null)" = true ]; }
exists() { docker inspect "$1" >/dev/null 2>&1; }
ok() { printf '  %-22s OK    %s\n' "$1" "$2"; }
bad() { printf '  %-22s DOWN  %s\n' "$1" "$2"; FAILED=1; }

# True once the SAM3 container has logged "Serving" since its last start.
sam3_serving() {
  local since
  since=$(docker inspect -f '{{.State.StartedAt}}' "$SAM3" 2>/dev/null) || return 1
  docker logs --since "$since" "$SAM3" 2>&1 | grep -q 'Serving /sam3_npu/segment_text'
}
gs_healthy() { curl -s -m 5 http://127.0.0.1:8770/health 2>/dev/null | grep -q '"ok": *true'; }

status() {
  FAILED=0
  echo "MoveIt Pro stack (start with: moveit_pro run)"
  for c in moveit_pro-runtime-1 moveit_pro-drivers-1; do
    if running "$c"; then ok "$c" "$(docker ps -f name="^$c\$" --format '{{.Status}}')"; else bad "$c" "not running"; fi
  done
  if running moveit_pro-drivers-1 && docker exec moveit_pro-drivers-1 pgrep -f shopping_list_server.py >/dev/null 2>&1; then
    ok "shopping_list_server" "in drivers"
  else
    bad "shopping_list_server" "not running in drivers (restart the stack)"
  fi
  local code
  code=$(curl -s -o /dev/null -m 3 -w '%{http_code}' http://127.0.0.1:8731/shopping_list.html 2>/dev/null)
  if [ "$code" = 200 ]; then ok "pane server :8731" "shopping_list.html 200"; else bad "pane server :8731" "HTTP ${code:-000} (it runs in the Runtime)"; fi

  echo "NPU services (start with: $0 start)"
  if ! running "$SAM3"; then bad "$SAM3" "not running"
  elif sam3_serving; then ok "$SAM3" "serving /sam3_npu/segment_text"
  else bad "$SAM3" "running but not serving yet (docker logs $SAM3)"; fi
  if ! running "$GS"; then bad "$GS" "not running"
  elif gs_healthy; then ok "$GS" "127.0.0.1:8770 health ok"
  else bad "$GS" "running but /health does not answer (docker logs $GS)"; fi
  # The compose profile's sidecar would serve the same service names beside sam3_npu_manual.
  if running moveit_pro-sam3_npu-1; then
    bad "moveit_pro-sam3_npu-1" "also running: two SAM3 servers on one service; docker stop moveit_pro-sam3_npu-1"
  fi

  echo "Host monitors (cron starts them; see scripts/iq10_monitors.sh)"
  for s in wristmon ctmon introspect; do
    if tmux has-session -t "$s" 2>/dev/null; then ok "tmux $s" ""; else printf '  %-22s off\n' "tmux $s"; fi
  done
  return "$FAILED"
}

# The image of the Pro install the stack runs: the base image next to the Runtime's.
pro_base_image() {
  if [ -n "${IMAGE:-}" ]; then echo "$IMAGE"; return; fi
  local img
  img=$(docker inspect -f '{{.Config.Image}}' moveit_pro-runtime-1 2>/dev/null) ||
    { echo "start the MoveIt Pro stack first (or set IMAGE=moveit-pro-base:<tag>)" >&2; return 1; }
  echo "${img/moveit-pro-runtime/moveit-pro-base}"
}

# Same container the workspace docker-compose.yaml's sam3_npu service describes (root, host IPC
# and PID, SYS_PTRACE, the board's read-only FastRPC files); see design_docs/iq10_sam3_npu_sidecar.md.
create_sam3() {
  local image; image=$(pro_base_image) || return 1
  echo "creating $SAM3 from $image"
  docker run -d --name "$SAM3" --log-opt max-size=50m --log-opt max-file=3 --network host --ipc host --pid host --cap-add SYS_PTRACE -u 0 \
    -e SAM3_NPU_DIR="$SAM3_NPU_DIR" -e USERNAME="$(id -un)" -e USER_UID="$(id -u)" \
    -e USER_WS="/home/$(id -un)/user_ws/" -e ROS_DOMAIN_ID="$ROS_DOMAIN_ID" \
    -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp -e USE_HOST_DDS=false \
    -e CYCLONEDDS_NETWORK_INTERFACE=lo -e CYCLONEDDS_PEER_ADDRESSES=127.0.0.1 \
    -e CYCLONEDDS_USE_MULTICAST=false -e CYCLONEDDS_MAX_AUTO_PARTICIPANT_INDEX=120 \
    -v "$WS:/home/$(id -un)/user_ws:ro" -v "$SAM3_NPU_DIR:$SAM3_NPU_DIR:ro" \
    -v /usr/lib/libcdsprpc.so:/usr/lib/libcdsprpc.so:ro -v /lib/libkiumd.so:/lib/libkiumd.so:ro \
    -v /lib/liblrmc.so:/lib/liblrmc.so:ro -v /usr/lib/rfsa:/usr/lib/rfsa:ro -v /vendor/dsp:/vendor/dsp:ro \
    --entrypoint /bin/bash "$image" -c 'exec ${USER_WS}src/sam3_npu_server/scripts/start_sam3_npu.sh' >/dev/null
}

create_gs() {
  local image; image=$(pro_base_image) || return 1
  echo "creating $GS from $image"
  ( cd "$GS_DIR" && IMAGE="$image" DETACH=1 ./run_in_container.sh "$GS" python3 serve_npu.py --port 8770 \
      --sam3-dir "$GS_MODELS" --blackout-below 0.75 --prompts product \
      --matcher-service /sam3_npu/embed_crops >/dev/null )
}

# wait_for <what> <check function> <seconds> <container>
wait_for() {
  local what=$1 check=$2 secs=$3 c=$4 i
  printf 'waiting for %s ' "$what"
  for ((i = 0; i < secs; i += 2)); do
    if "$check"; then echo " up"; return 0; fi
    running "$c" || { echo " - $c stopped; last log lines:"; docker logs --tail 15 "$c" 2>&1; return 1; }
    printf .; sleep 2
  done
  echo " - not up after ${secs} s (docker logs $c)"; return 1
}

start() {
  if ! running "$SAM3"; then
    if exists "$SAM3"; then echo "starting $SAM3"; docker start "$SAM3" >/dev/null; else create_sam3 || return 1; fi
  fi
  # Loading the SAM3 context takes about 10 s. If it never comes up, the DSP may be wedged:
  # see "Checks when it does not come up" in computer_setup/qc_ubuntu_pr_2f85_hw_setup.md.
  wait_for "SAM3 on the NPU" sam3_serving 120 "$SAM3" || return 1
  if ! running "$GS"; then
    if exists "$GS"; then echo "starting $GS"; docker start "$GS" >/dev/null; else create_gs || return 1; fi
  fi
  wait_for "the GraspScout server" gs_healthy 120 "$GS" || return 1
  echo
  status
}

recreate() {
  docker rm -f "$GS" "$SAM3" >/dev/null 2>&1
  create_sam3 && wait_for "SAM3 on the NPU" sam3_serving 120 "$SAM3" &&
    create_gs && wait_for "the GraspScout server" gs_healthy 120 "$GS" && { echo; status; }
}

case "${1:-status}" in
  status) status ;;
  start) start ;;
  recreate) recreate ;;
  *) sed -n '2,15p' "$0" | sed 's/^# \{0,1\}//'; exit 2 ;;
esac
