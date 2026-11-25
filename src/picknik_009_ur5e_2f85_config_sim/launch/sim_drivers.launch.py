"""Drivers launch for the 2F-85 sim: the Nyx path-traced camera colour, and sim stand-ins.

Replaces the 2F-85 hardware leaf's drivers launch (real cameras, Orbbec mount transform); MuJoCo
itself runs from the ros2_control description. MOVEIT_PRO_CAMERA_RENDERER picks the renderer, as
urdf/ur_mujoco_ros2_control.xacro reads it: nyx (this config's default) has the Nyx nodes publish
the colour and camera_info topics MuJoCo no longer advertises; both publishes Nyx beside MuJoCo
under <camera>/nyx/; opengl (or mujoco) starts nothing here. Before the nodes start, the scene
is exported to $USER_WS/.nyx_scenes/<this package>, only when the installed MJCF changed.
Whatever the renderer, it also starts sim_zero_ftsensor.py, the stand-in for the UR driver's
wrist-sensor zero service, which the bag descent calls first. See design_docs/sim_2f85.md.
"""

import os

from launch import LaunchDescription
from launch.actions import ExecuteProcess, LogInfo, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node
from ament_index_python.packages import get_package_prefix, get_package_share_directory

PACKAGE = "picknik_009_ur5e_2f85_config_sim"
RENDERERS = ("nyx", "both", "opengl", "mujoco")
# camera -> (colour topic, camera_info topic), the hardware drivers' names; see the <sensor>
# blocks in urdf/ur_mujoco_ros2_control.xacro.
CAMERAS = {
    "scene_camera": ("/camera/scene_camera/color/image_raw", "/camera/scene_camera/color/camera_info"),
    "wrist_orbbec": ("/camera/wrist_orbbec/color/image_raw", "/camera/wrist_orbbec/color/camera_info"),
    "overview_camera": ("/camera/overview_camera/color/image_raw", "/camera/overview_camera/color/camera_info"),
}
# MuJoCo's render_publish_rate in the ros2_control description.
RATE_HZ = "10"


def generate_launch_description():
    renderer = os.environ.get("MOVEIT_PRO_CAMERA_RENDERER", "") or "nyx"
    if renderer not in RENDERERS:
        raise RuntimeError(
            f"MOVEIT_PRO_CAMERA_RENDERER is '{renderer}'; this config accepts {', '.join(RENDERERS)}."
        )
    # The UR driver's wrist-sensor zero, which the sim has no io_and_status_controller for.
    stand_ins = [Node(package=PACKAGE, executable="sim_zero_ftsensor.py", name="sim_zero_ftsensor", output="screen")]
    if renderer in ("opengl", "mujoco"):
        return LaunchDescription(stand_ins + [LogInfo(msg="Camera colour from MuJoCo; no Nyx nodes.")])

    # Imported only when Nyx is wanted, so an image without it can still run the opengl path.
    from picknik_nyx_renderer.runtime_env import renderer_environment

    env = renderer_environment()
    mjcf = os.path.join(get_package_share_directory(PACKAGE), "mjcf", "scene.xml")
    user_ws = os.environ.get("USER_WS", os.path.join(os.environ.get("HOME", "/root"), "user_ws"))
    scene_dir = os.path.join(user_ws, ".nyx_scenes", PACKAGE)
    wrapper = os.path.join(get_package_prefix(PACKAGE), "lib", PACKAGE, "nyx_with_package_uri.py")

    export = ExecuteProcess(
        cmd=[wrapper, "export-if-stale", "--mjcf", mjcf, "--out-dir", scene_dir],
        additional_env=env,
        output="screen",
        name="nyx_export_scene",
    )
    namespace = "" if renderer == "nyx" else "nyx"
    cameras = []
    for camera, (color_topic, info_topic) in CAMERAS.items():
        if namespace:
            prefix = color_topic.rsplit("/color/", 1)[0] + "/nyx/color"
            color_topic, info_topic = prefix + "/image_raw", prefix + "/camera_info"
        source = f"{camera}/{namespace}" if namespace else camera
        cameras.append(
            Node(
                package=PACKAGE,
                executable="nyx_with_package_uri.py",
                name=f"nyx_camera_{camera}",
                arguments=[
                    "camera", "--mjcf", mjcf, "--scene-dir", scene_dir, "--camera", camera,
                    "--rate", RATE_HZ, f"--topic-namespace={namespace}",
                ],
                remappings=[(f"{source}/color", color_topic), (f"{source}/camera_info", info_topic)],
                additional_env=env,
                output="screen",
            )
        )

    def after_export(event, _context):
        if event.returncode != 0:
            return [LogInfo(msg=f"Nyx scene export failed (exit {event.returncode}); no Nyx cameras.")]
        return cameras

    return LaunchDescription(
        stand_ins + [export, RegisterEventHandler(OnProcessExit(target_action=export, on_exit=after_export))]
    )
