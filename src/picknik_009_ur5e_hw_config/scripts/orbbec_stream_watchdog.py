#!/usr/bin/env python3
# Copyright 2026 PickNik Inc.
#
# Reboots the wrist Orbbec through its driver when it stops delivering frames.
#
# About one start in two or three, the Gemini 305 opens, logs every stream as
# enabled, and then sends nothing, with no error from the driver. It does not
# recover by itself, and relaunching the node does not reliably fix it. The
# driver's reboot_device service does, in place and without root. This node
# watches one camera_info topic (one small message per frame) and calls that
# service when it goes quiet.
#
# It also keeps the colour controls the launch asked for. The camera puts its
# colour controls back to auto exposure whenever its stream opens (after the
# driver has applied the launch values) and after every reboot, and the driver's
# get_color_* services do not show it. With camera_node and metadata_topic set,
# this reads the fixed values from the driver's own parameters, watches what the
# camera reports in each frame's metadata, and sets them again through the
# driver's set_color_* services when they differ.
#
# And it says when the stream is fit to take a picture from: it republishes each
# camera_info on <camera_info_topic>_ready once frames have arrived without a
# break for ready_after_s, so the first frames after a reconnect, exposed before
# the camera settles on the fixed values, are not used. Get Wrist Image (2F-85)
# waits on that topic. See design_docs/orbbec_wrist_camera.md.

import json
import time

import rclpy
from orbbec_camera_msgs.msg import Metadata
from orbbec_camera_msgs.srv import SetInt32
from rcl_interfaces.srv import GetParameters
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo
from std_srvs.srv import Empty, SetBool

# Driver parameters that hold the launch's colour controls.
COLOR_PARAMS = ("enable_color_auto_exposure", "color_exposure", "color_gain")
# Seconds after which colour control calls that got no answer are given up.
SET_GIVE_UP_S = 5.0


def stream_ready(stream_since, now, ready_after):
    """True once the current unbroken run of frames has lasted ready_after seconds."""
    return stream_since is not None and now - stream_since >= ready_after


class OrbbecStreamWatchdog(Node):
    def __init__(self):
        super().__init__("orbbec_stream_watchdog")
        self._topic = self.declare_parameter("camera_info_topic", "").value
        service = self.declare_parameter("reboot_service", "").value
        # No frame for this long counts as a stall.
        self._stall_timeout = self.declare_parameter("stall_timeout_s", 10.0).value
        # Time a start or a reboot gets before it is judged. Doubles after each
        # reboot that brings no frame (an unplugged camera), up to the maximum.
        self._grace = self.declare_parameter("recovery_grace_s", 30.0).value
        self._max_grace = self.declare_parameter("max_recovery_grace_s", 300.0).value
        if not self._topic or not service:
            raise ValueError("camera_info_topic and reboot_service must be set")

        # Frames must have come this long without a break before they are
        # republished as ready; a gap longer than ready_gap_s restarts the count.
        self._ready_after = self.declare_parameter("ready_after_s", 1.0).value
        self._ready_gap = self.declare_parameter("ready_gap_s", 0.25).value
        ready_topic = self.declare_parameter("ready_topic", f"{self._topic}_ready").value
        self._ready_pub = self.create_publisher(CameraInfo, ready_topic, qos_profile_sensor_data)

        self._client = self.create_client(Empty, service)
        self.create_subscription(
            CameraInfo, self._topic, self._on_frame, qos_profile_sensor_data
        )
        now = time.monotonic()
        self._last_frame = now
        self._stream_since = None  # when the current unbroken run of frames began
        self._judge_after = now + self._grace
        self._current_grace = self._grace
        self._streaming = False
        self.create_timer(1.0, self._check)

        # Colour controls (optional).
        camera_node = self.declare_parameter("camera_node", "").value
        metadata_topic = self.declare_parameter("metadata_topic", "").value
        # Seconds between two attempts to set the controls again.
        self._color_retry = self.declare_parameter("color_retry_s", 3.0).value
        self._wanted = None  # (exposure, gain) once read; False: auto, nothing to keep
        self._setting = False
        self._last_set = 0.0
        if camera_node and metadata_topic:
            namespace = camera_node.rsplit("/", 1)[0]
            self._params = self.create_client(GetParameters, f"{camera_node}/get_parameters")
            self._set_auto = self.create_client(SetBool, f"{namespace}/set_color_auto_exposure")
            self._set_exposure = self.create_client(SetInt32, f"{namespace}/set_color_exposure")
            self._set_gain = self.create_client(SetInt32, f"{namespace}/set_color_gain")
            self.create_subscription(Metadata, metadata_topic, self._on_metadata, 10)

    def _on_frame(self, msg):
        now = time.monotonic()
        if self._stream_since is None or now - self._last_frame > self._ready_gap:
            self._stream_since = now
        self._last_frame = now
        if not self._streaming:
            self.get_logger().info(f"Frames arriving on {self._topic}")
        self._streaming = True
        self._current_grace = self._grace
        if stream_ready(self._stream_since, now, self._ready_after):
            self._ready_pub.publish(msg)

    def _on_metadata(self, msg):
        now = time.monotonic()
        # A set still unanswered after a while was lost (a reboot in the middle of
        # it, 2026-12-02); without this the controls were never set again.
        if self._setting and now - self._last_set > SET_GIVE_UP_S:
            self.get_logger().warn("Colour control calls got no answer; trying again")
            self._setting = False
        if self._wanted is False or self._setting or now - self._last_set < self._color_retry:
            return
        if self._wanted is None:
            self._read_wanted()
            return
        try:
            seen = json.loads(msg.json_data)
            auto, exposure, gain = int(seen["auto_exposure"]), int(seen["exposure"]), int(seen["gain"])
        except (ValueError, KeyError, TypeError):
            return
        want_exposure, want_gain = self._wanted
        if auto == 0 and exposure == want_exposure and gain == want_gain:
            return
        if not all(c.service_is_ready() for c in (self._set_auto, self._set_exposure, self._set_gain)):
            return
        self.get_logger().warn(
            f"Camera colour controls are auto exposure {auto}, exposure {exposure}, gain {gain}; "
            f"setting auto exposure off, exposure {want_exposure}, gain {want_gain} again"
        )
        self._setting, self._last_set = True, now
        # In order: the exposure and gain only hold with auto exposure off.
        self._set_auto.call_async(SetBool.Request(data=False)).add_done_callback(
            lambda _f: self._set_exposure.call_async(SetInt32.Request(data=want_exposure)).add_done_callback(
                lambda _g: self._set_gain.call_async(SetInt32.Request(data=want_gain)).add_done_callback(
                    self._done_setting)))

    def _done_setting(self, _future):
        self._setting = False
        self._last_set = time.monotonic()

    def _read_wanted(self):
        if not self._params.service_is_ready():
            return
        self._setting, self._last_set = True, time.monotonic()
        future = self._params.call_async(GetParameters.Request(names=list(COLOR_PARAMS)))
        future.add_done_callback(self._on_wanted)

    def _on_wanted(self, future):
        self._setting = False
        try:
            auto, exposure, gain = future.result().values
        except (TypeError, ValueError, AttributeError):
            return  # tried again on a later frame
        if auto.bool_value or exposure.integer_value <= 0 or gain.integer_value < 0:
            self._wanted = False
            self.get_logger().info("Colour auto exposure is on in the launch; not keeping fixed values")
            return
        self._wanted = (exposure.integer_value, gain.integer_value)
        self._last_set = 0.0
        self.get_logger().info(
            f"Keeping colour auto exposure off, exposure {exposure.integer_value}, gain {gain.integer_value}"
        )

    def _check(self):
        now = time.monotonic()
        if now < self._judge_after or now - self._last_frame < self._stall_timeout:
            return
        self._streaming = False
        if not self._client.service_is_ready():
            self.get_logger().warn(
                f"No frames on {self._topic} and {self._client.srv_name} is not "
                "available; is the camera node running?",
                throttle_duration_sec=60.0,
            )
            return
        self.get_logger().warn(
            f"No frames on {self._topic} for {now - self._last_frame:.0f} s; "
            f"calling {self._client.srv_name}"
        )
        self._client.call_async(Empty.Request())
        self._judge_after = now + self._current_grace
        self._current_grace = min(self._current_grace * 2.0, self._max_grace)


def main():
    rclpy.init()
    node = OrbbecStreamWatchdog()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
