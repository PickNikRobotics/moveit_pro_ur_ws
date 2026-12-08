#!/usr/bin/env bash
# Bring the 2F-85 wrist Orbbec's driver back when it dies or hangs. Run from the host;
# long-running, Ctrl-C stops it. Alongside the drivers launch's orbbec_stream_watchdog, not
# instead of it: the watchdog reboots a camera that stops sending frames, re-applies the colour
# controls and publishes the frames-ready signal Get Wrist Image waits for, but it can only
# call the driver, so a driver that crashed (component_container exit code 11 after "Device
# response with bad magic") or hangs opening the camera stays down until a drivers restart.
#
# Every POLL_S it checks, for free, that the driver's component_container is running and how
# old the newest frame is (a small subscriber inside the drivers container touches FRAME_FILE in
# the directory the container shares with the host). Then:
#   - the camera reset or re-enumerated on USB (the kernel puts its power/control back to
#     "auto", which this script sees on its next poll) and frames stopped: restart the driver at
#     once, without waiting for the watchdog's stall timeout and reboot (2026-12-03 17:38: a
#     port reset on USB 3, back only after the watchdog's reboot, 24 s in all);
#   - driver gone: start it again at once;
#   - driver running but no frame for HUNG_S, longer than one of the watchdog's reboots takes:
#     stop it (it holds the camera), wait for the Orbbec to be back on the USB bus, start it
#     again;
#   - before either start, a camera on a USB 2 link has its USB port reset, so it negotiates
#     USB 3 again. On the IQ10 the USB 3 link drops and the camera comes straight back as a
#     USB 2 device; the driver crashed at the drop, and a new one got no frames over USB 2;
#     Once a reset leaves it at USB 2, no more resets until the link is seen at USB 3 again: on a
#     cable that has lost its USB 3 pairs every reset only re-enumerated the camera again, about
#     13 s a round (2026-12-08, all afternoon at 480 Mbps);
#   - a driver started that sends no frame in EARLY_REBOOT_S: reboot the camera through the
#     driver's reboot_device at once. On the USB 2 link the camera came up only after such a
#     reboot, which the watchdog makes only after its start-up grace (30 s), and every round
#     took about 40 s (2026-12-08);
#   - Orbbec not on the USB bus: say so; that needs a replug.
# It also keeps USB runtime power management off for the Orbbec (USB_PM_OFF=1, the default),
# which the kernel turns back on for every re-enumeration.
# Each restart also restarts the watchdog, from the command line saved while it was healthy: it
# reboots the camera only while the driver's reboot_device is up, and a reboot in the middle of
# a driver start makes the outage longer, while a new watchdog waits its start-up grace before
# judging the stream. It still re-applies the colour controls and the frames-ready signal.
# The driver is started from the wrist Orbbec include of cameras.launch.xml (its args read from
# the file, the preset chosen by the topic the watchdog watches), in a launch this script
# starts in the container; a drivers restart replaces it with the normal one. It never restarts
# the drivers container (that drops arm control). Every event is logged with a timestamp, so
# the log is also the record of how often this happens.
#
# Env: CONTAINER, POLL_S, FAST_STALL_S, HUNG_S, RETRY_S, REBOOT_WAIT_S, EARLY_REBOOT_S (0: off), USB2_RESET (0: never),
# USB_PM_OFF, STARTUP_GRACE_S, LOG_MAX_BYTES, WS (workspace with
# cameras.launch.xml; default: this script's workspace). See design_docs/scene_camera_recovery.md.
set -uo pipefail

CONTAINER="${CONTAINER:-moveit_pro-drivers-1}"
POLL_S="${POLL_S:-1}"
FAST_STALL_S="${FAST_STALL_S:-2}"
HUNG_S="${HUNG_S:-30}"
RETRY_S="${RETRY_S:-30}"
REBOOT_WAIT_S="${REBOOT_WAIT_S:-15}"
EARLY_REBOOT_S="${EARLY_REBOOT_S:-8}"
USB2_RESET="${USB2_RESET:-1}"
# Set once a USB port reset leaves the camera at USB 2; cleared when it is seen at USB 3.
usb2_reset_futile=0
USB_PM_OFF="${USB_PM_OFF:-1}"
STARTUP_GRACE_S="${STARTUP_GRACE_S:-45}"
LOG_MAX_BYTES="${LOG_MAX_BYTES:-50000000}"
WS="${WS:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
CAMERAS_LAUNCH="$WS/src/picknik_009_ur5e_hw_config/launch/cameras.launch.xml"
ORBBEC_ID=2bc5:0840
USER_NAME="$(id -un)"
DRIVER_RE='[c]omponent_container.*__ns:=/camera/wrist_orbbec( |$)'
WATCHDOG_RE='[o]rbbec_stream_watchdog.py'
LAUNCH_FILE=/tmp/wrist_orbbec_driver_relaunch.launch.py
RELAUNCH_LOG=/tmp/wrist_orbbec_driver_relaunch.log
ENV_FILE=/tmp/wrist_orbbec_driver_env.sh
FRAME_WATCH=/tmp/wrist_orbbec_driver_frame_watch.py
WATCHDOG_CMD=/tmp/wrist_orbbec_watchdog_cmdline
WATCHDOG_LOG=/tmp/wrist_orbbec_watchdog_relaunch.log
# The drivers container mounts the host's ~/.ros/log_moveit_pro at ~/.ros/log.
FRAME_FILE_HOST="$HOME/.ros/log_moveit_pro/wrist_orbbec_driver_last_frame"
FRAME_FILE_CONTAINER="/home/$USER_NAME/.ros/log/wrist_orbbec_driver_last_frame"

log() { echo "[$(date '+%F %T')] $*"; }
container_running() { [ "$(docker inspect -f '{{.State.Running}}' "$CONTAINER" 2>/dev/null)" = true ]; }
container_instance() { docker inspect -f '{{.State.StartedAt}}' "$CONTAINER" 2>/dev/null; }
container_age() {
    local s; s=$(date -d "$(container_instance)" +%s 2>/dev/null) || { echo 0; return; }
    echo $(($(date +%s) - s))
}
usb_present() { lsusb -d "$ORBBEC_ID" >/dev/null 2>&1; }
in_container() { docker exec -u "$USER_NAME" "$CONTAINER" bash -c "$1" 2>/dev/null; }
driver_running() { in_container "pgrep -f '$DRIVER_RE' >/dev/null"; }
frame_age() {
    local t; t=$(stat -c %Y "$FRAME_FILE_HOST" 2>/dev/null) || { echo 99999; return; }
    echo $(($(date +%s) - t))
}

# The environment of the drivers launch's own watchdog (ROS, DDS, the overlay), for every node
# this script starts in the container, and the camera_info topic it watches. Empty if the
# watchdog is not running.
read_watchdog() {
    in_container "
        p=\$(pgrep -f '$WATCHDOG_RE' | head -1); [ -n \"\$p\" ] || exit 1
        python3 -I -c 'import shlex, sys
for x in open(\"/proc/%s/environ\" % sys.argv[1], \"rb\").read().split(b\"\\0\"):
    k, _, v = x.decode(errors=\"replace\").partition(\"=\")
    if _ and k.isidentifier(): print(\"export \" + k + \"=\" + shlex.quote(v))' \$p > $ENV_FILE || exit 1
        for f in \$(tr '\0' '\n' < /proc/\$p/cmdline | grep -A1 -- --params-file | grep -v -- '^--'); do
            grep -h 'camera_info_topic:' \"\$f\" 2>/dev/null
        done | head -1 | awk '{print \$2}'"
}

# Save the healthy watchdog's command line, with its --params-file arguments pointing at copies
# (the launch's own files are temporary), once per container lifetime.
save_watchdog_cmd() {
    in_container "
        [ -s $WATCHDOG_CMD ] && exit 0
        p=\$(pgrep -f '$WATCHDOG_RE' | head -1); [ -n \"\$p\" ] || exit 1
        mapfile -d '' -t cmd < /proc/\$p/cmdline
        out=() n=0 prev=
        for a in \"\${cmd[@]}\"; do
            if [ \"\$prev\" = --params-file ]; then
                n=\$((n + 1)); cp \"\$a\" /tmp/wrist_orbbec_watchdog_params_\$n.yaml || exit 1
                a=/tmp/wrist_orbbec_watchdog_params_\$n.yaml
            fi
            out+=(\"\$a\"); prev=\$a
        done
        printf '%s\\0' \"\${out[@]}\" > $WATCHDOG_CMD.tmp && mv $WATCHDOG_CMD.tmp $WATCHDOG_CMD"
}
# Whether the watchdog called reboot_device in the last REBOOT_WAIT_S: the drivers launch's one
# logs to the container log, one this script restarted to its own file.
watchdog_rebooted_recently() {
    docker logs --since "${REBOOT_WAIT_S}s" "$CONTAINER" 2>&1 | grep -q "calling .*reboot_device" && return 0
    in_container "[ -f $WATCHDOG_LOG ] && [ \$((\$(date +%s) - \$(stat -c %Y $WATCHDOG_LOG))) -le $REBOOT_WAIT_S ] \
        && tail -n 5 $WATCHDOG_LOG | grep -q 'calling .*reboot_device'"
}
stop_watchdog() {
    in_container "[ -s $WATCHDOG_CMD ]" || return 1
    docker exec -u 0 "$CONTAINER" pkill -f "$WATCHDOG_RE" 2>/dev/null
    return 0
}
start_watchdog() {
    docker exec -d -u "$USER_NAME" "$CONTAINER" bash -c \
        "source $ENV_FILE; mapfile -d '' -t cmd < $WATCHDOG_CMD; exec \"\${cmd[@]}\" >> $WATCHDOG_LOG 2>&1"
}

# The launch file for the driver alone, from the wrist Orbbec include of cameras.launch.xml.
# $(var orbbec_preset) and $(var orbbec_combined) are the include's per-mode lets, chosen by
# the topic the watchdog watches (left_color: Dual Color Streams); any other substitution there
# stops the script, so a changed include is noticed rather than launched wrong.
write_launch_file() {
    local topic=$1 dual=false
    [[ $topic == */left_color/* ]] && dual=true
    python3 -I - "$CAMERAS_LAUNCH" "$dual" > /tmp/wrist_orbbec_driver_relaunch.launch.py.host <<'EOF' || return 1
import re, sys, xml.etree.ElementTree as ET
path, dual = sys.argv[1], sys.argv[2] == "true"
lets = {"orbbec_preset": "Dual Color Streams" if dual else "Default",
        "orbbec_combined": "false" if dual else "true"}
root = ET.parse(path).getroot()
group = inc = None
for g in root.iter("group"):
    for i in g.findall("include"):
        if "find-pkg-share orbbec_camera)/launch/" in i.get("file", ""):
            group, inc = g, i
if inc is None:
    sys.exit("no orbbec_camera include in " + path)
launch_name = inc.get("file").rsplit("/", 1)[1]
args = {}
for a in inc.findall("arg"):
    v = a.get("value")
    for name in re.findall(r"\$\(var (\w+)\)", v):
        if name not in lets:
            sys.exit("unresolved $(var %s) in the wrist Orbbec include" % name)
        v = v.replace("$(var %s)" % name, lets[name])
    if "$(" in v:
        sys.exit("unresolved substitution in arg %s: %s" % (a.get("name"), v))
    args[a.get("name")] = v
remaps = [(r.get("from"), r.get("to")) for r in group.findall("set_remap")]
print('''import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import PushRosNamespace, SetRemap

def generate_launch_description():
    inc = IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
        get_package_share_directory("orbbec_camera"), "launch", %r)),
        launch_arguments=%r.items())
    return LaunchDescription([GroupAction([PushRosNamespace("camera")]
        + [SetRemap(src=a, dst=b) for a, b in %r] + [inc])])''' % (launch_name, args, remaps))
EOF
    docker cp /tmp/wrist_orbbec_driver_relaunch.launch.py.host "$CONTAINER:$LAUNCH_FILE" >/dev/null
}

# A subscriber that touches the frame file on every camera_info (one per frame, a few hundred
# bytes), started once per container and again if it died. 1 when it had to be started.
ensure_frame_watch() {
    local topic=$1
    in_container "pgrep -f '[w]rist_orbbec_driver_frame_watch' >/dev/null" && return 0
    docker exec -i -u "$USER_NAME" "$CONTAINER" bash -c "cat > $FRAME_WATCH" <<EOF
import os, rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo
rclpy.init()
node = rclpy.create_node("wrist_orbbec_driver_frame_watch")
path = "$FRAME_FILE_CONTAINER"
def touch(_):
    with open(path, "a"):
        os.utime(path, None)
node.create_subscription(CameraInfo, "$topic", touch, qos_profile_sensor_data)
rclpy.spin(node)
EOF
    docker exec -d -u "$USER_NAME" "$CONTAINER" bash -c \
        "source $ENV_FILE; exec python3 -u $FRAME_WATCH > /tmp/wrist_orbbec_driver_frame_watch.log 2>&1"
    return 1  # just started: its frame file is not current yet
}

# As root, so it also stops a driver started by hand as another user.
stop_driver() {
    docker exec -u 0 "$CONTAINER" bash -c "
        pkill -INT -f '[r]os2 launch /tmp/wrist_orbbec' || true
        pkill -f '$DRIVER_RE' || true
        for _ in 1 2 3 4 5 6; do pgrep -f '$DRIVER_RE' >/dev/null || exit 0; sleep 0.5; done
        pkill -9 -f '$DRIVER_RE' || true; sleep 0.5" 2>/dev/null
}

start_driver() {
    # Appended, so the size cap below can empty it while the node writes.
    docker exec -d -u "$USER_NAME" "$CONTAINER" bash -c \
        "source $ENV_FILE; exec ros2 launch $LAUNCH_FILE >> $RELAUNCH_LOG 2>&1"
}

# Wait until frames come again after a start, up to RETRY_S. 0: frames are back. With no frame
# after EARLY_REBOOT_S, reboot the camera through the driver once (see the top of this file).
wait_for_frames() {
    local start=$1 i
    for ((i = 1; i <= RETRY_S; i++)); do
        sleep 1
        (($(stat -c %Y "$FRAME_FILE_HOST" 2>/dev/null || echo 0) >= start)) && return 0
        driver_running || return 1
        if ((EARLY_REBOOT_S > 0 && i == EARLY_REBOOT_S)); then
            if in_container "source $ENV_FILE; timeout 8 ros2 service call /camera/wrist_orbbec/reboot_device std_srvs/srv/Empty > /dev/null 2>&1"; then
                log "wrist driver:   no frames ${i} s after the start; rebooted the camera through the driver."
            else
                log "wrist driver:   no frames ${i} s after the start; the driver's reboot_device did not answer."
            fi
        fi
    done
    return 1
}

# The Orbbec's sysfs device directory, empty when it is not on the bus.
orbbec_sysfs() {
    local d
    for d in /sys/bus/usb/devices/*; do
        [ "$(cat "$d/idVendor" 2>/dev/null):$(cat "$d/idProduct" 2>/dev/null)" = "$ORBBEC_ID" ] \
            && { echo "$d"; return; }
    done
}
orbbec_speed() { local d; d=$(orbbec_sysfs); [ -n "$d" ] && cat "$d/speed"; }

# Keep USB runtime power management off for the Orbbec (power/control "on"), with USB_PM_OFF=1.
# A re-enumerated device starts at the kernel default ("auto") again, so this is checked every
# poll (a sysfs read) and written, from the privileged drivers container, only when it is not.
# 1 when it found "auto": the camera has been reset or re-enumerated since the last poll.
usb_pm_off() {
    local d; d=$(orbbec_sysfs); [ -n "$d" ] || return 0
    [ "$(cat "$d/power/control" 2>/dev/null)" = on ] && return 0
    [ "$USB_PM_OFF" = 1 ] || return 0
    if docker exec -u 0 "$CONTAINER" sh -c "echo on > $d/power/control" 2>/dev/null; then
        log "wrist driver: USB power management off for the Orbbec ($(basename "$d"))."
    else
        log "wrist driver: could not turn USB power management off for the Orbbec ($d)."
    fi
    return 1
}

# Reset the Orbbec's USB port (USBDEVFS_RESET, from the privileged drivers container), so a
# camera that fell back to a USB 2 link negotiates USB 3 again, then wait for it to come back.
usb_reset_orbbec() {
    local d dev
    d=$(orbbec_sysfs); [ -n "$d" ] || return 1
    dev=$(printf '/dev/bus/usb/%03d/%03d' "$(cat "$d/busnum")" "$(cat "$d/devnum")")
    docker exec -u 0 "$CONTAINER" python3 -I -c '
import fcntl, os, sys
fd = os.open(sys.argv[1], os.O_WRONLY)
fcntl.ioctl(fd, 21780, 0)' "$dev" 2>/dev/null
    sleep 1
    for ((i = 0; i < 20; i++)); do [ "$(orbbec_speed)" = 5000 ] && return 0; sleep 0.5; done
    return 1
}

restart_driver() {
    local why=$1 start t0=$SECONDS speed
    log "wrist driver: $why."
    stop_watchdog && watchdog_stopped=1 || watchdog_stopped=0
    stop_driver
    for ((i = 0; i < 20; i++)); do usb_present && break; sleep 0.5; done
    if ! usb_present; then
        log "wrist driver:   the Orbbec is not on the USB bus; it needs a replug."
        ((watchdog_stopped)) && start_watchdog
        return 1
    fi
    # A dropped USB 3 link comes back as USB 2 (2026-12-03 on the IQ10: the driver crashed at
    # the drop, and on the USB 2 link a new driver opened the camera but got no frames).
    speed=$(orbbec_speed)
    [ "$speed" = 5000 ] && usb2_reset_futile=0
    if [ "$speed" != 5000 ] && [ "$USB2_RESET" = 1 ] && ((!usb2_reset_futile)); then
        log "wrist driver:   the Orbbec is on a ${speed} Mbps (USB 2) link; resetting its USB port."
        if usb_reset_orbbec; then
            log "wrist driver:   back on USB 3."
        else
            usb2_reset_futile=1
            log "wrist driver:   still at $(orbbec_speed) Mbps after the reset; starting the driver anyway (no more resets until it is seen at USB 3)."
        fi
    elif [ "$speed" != 5000 ]; then
        log "wrist driver:   the Orbbec is on a ${speed} Mbps (USB 2) link; not resetting it (a reset did not bring USB 3 back)."
    fi
    start=$(date +%s)
    start_driver
    ((watchdog_stopped)) && start_watchdog
    if wait_for_frames "$start"; then
        log "wrist driver:   publishing again ($((SECONDS - t0)) s)."
        return 0
    fi
    log "wrist driver:   no frames ${RETRY_S} s after the start; last lines of its log:"
    in_container "grep -vE '^\s*$' $RELAUNCH_LOG | tail -n 3" | sed 's/^/      /'
    return 1
}

[ -f "$CAMERAS_LAUNCH" ] || { echo "No $CAMERAS_LAUNCH." >&2; exit 1; }
log "Watching the wrist Orbbec driver in $CONTAINER (restart when it is gone or has sent no frame for ${HUNG_S} s)."
while true; do
    until container_running; do sleep 2; done
    instance=$(container_instance)
    topic=""
    until [ -n "$topic" ] || [ "$(container_instance)" != "$instance" ]; do
        topic=$(read_watchdog) || topic=""
        [ -n "$topic" ] || sleep 2
    done
    [ -n "$topic" ] || continue
    if ! write_launch_file "$topic"; then
        log "Cannot build the driver's launch from $CAMERAS_LAUNCH; stopping."
        exit 1
    fi
    save_watchdog_cmd || log "wrist driver: could not save the watchdog's command line; restarts leave it running."
    log "wrist driver: frames via $topic (USB link $(orbbec_speed) Mbps)."
    usb_event=-1000
    next_try=0
    # Not before the frame watcher has been up a few seconds: with no frame file yet, a
    # healthy camera looked hung.
    watch_up=$SECONDS
    while container_running && [ "$(container_instance)" = "$instance" ]; do
        sleep "$POLL_S"
        usb_pm_off || usb_event=$SECONDS
        ensure_frame_watch "$topic" || watch_up=$SECONDS
        (($(container_age) >= STARTUP_GRACE_S)) || continue
        ((SECONDS - watch_up >= 8)) || continue
        in_container "[ \$(stat -c %s $RELAUNCH_LOG 2>/dev/null || echo 0) -lt $LOG_MAX_BYTES ] || : > $RELAUNCH_LOG"
        ((SECONDS >= next_try)) || continue
        age=$(frame_age)
        if ! driver_running; then
            restart_driver "the driver is not running (no frame for ${age} s)" || next_try=$((SECONDS + RETRY_S))
        elif ((SECONDS - usb_event <= 15 && age >= FAST_STALL_S)); then
            usb_event=-1000
            restart_driver "the camera reset on USB and has sent no frame for ${age} s" || next_try=$((SECONDS + RETRY_S))
        elif ((age > HUNG_S)); then
            # The watchdog's wait grows after each reboot, so it can call reboot_device just
            # before this; restarting the driver under that reboot cost a second outage
            # (2026-12-03 17:18). Let a fresh reboot finish first; a driver that does not answer
            # it is still restarted next time round.
            if watchdog_rebooted_recently; then
                log "wrist driver: no frame for ${age} s, but the watchdog just rebooted the camera; waiting ${REBOOT_WAIT_S} s."
                next_try=$((SECONDS + REBOOT_WAIT_S))
                continue
            fi
            restart_driver "running but no frame for ${age} s" || next_try=$((SECONDS + RETRY_S))
        fi
    done
    log "$CONTAINER restarted or stopped; waiting for it."
done
