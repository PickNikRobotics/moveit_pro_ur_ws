#!/usr/bin/env bash
# Watch the 2F-85 wrist Orbbec and bring it back when it stops sending frames. Run from the
# host; long-running, Ctrl-C stops it. It is monitor_scene_camera.sh's wrist loop on its own:
# a few seconds into a stall it reboots the camera through its driver's reboot_device, then
# again at a fixed interval until frames return, and it stops the drivers launch's
# orbbec_stream_watchdog while it runs (that one waits longer after each failed reboot). It
# never restarts the drivers container. Says so when the Orbbec is off the USB bus, which
# needs a replug. See design_docs/scene_camera_recovery.md.
#
# Env: CONTAINER, WRIST_STALL_S, WRIST_RETRY_S, WRIST_STARTUP_GRACE_S (see that script).
WRIST_ONLY=1 exec "$(dirname "${BASH_SOURCE[0]}")/monitor_scene_camera.sh" "$@"
