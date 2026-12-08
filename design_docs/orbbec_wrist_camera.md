# Orbbec Wrist Camera

## What it does, at a glance

The Orbbec Gemini 305 is the wrist RGB-D camera in the 2F-85 HW config, launched
as `wrist_orbbec` from
[`cameras.launch.xml`](../src/picknik_009_ur5e_hw_config/launch/cameras.launch.xml)
through the `orbbec_camera` driver's `gemini305.launch.py`, under
`/camera/wrist_orbbec/...`. EPick HW still uses the wrist D415, and sim has no
Orbbec. The 2F launch wrapper selects the Orbbec RGB-D preset, disables the wrist
D415, and uses the sole attached D415 as `scene_camera`.

It has two modes, chosen by the `wrist_orbbec_dual_color` launch arg:

- **Dual Color Streams (the default).** Each of the two color lenses on its own
  topic, `left_color/...` and `right_color/...`. The device turns depth off in this
  preset, so there is no `depth/` or point cloud.
- **Default preset.** One `color/image_raw`, plus `depth/image_raw` and
  `depth/points`. The launch asks for uncompressed YUYV color; see below.

A small watchdog,
[`orbbec_stream_watchdog.py`](../src/picknik_009_ur5e_hw_config/scripts/orbbec_stream_watchdog.py),
runs beside the driver and reboots the camera through the driver when its frames stop.

The 2F hardware `Get Wrist Image` / `Get Wrist Point Cloud` subtree variants
read the Orbbec color and registered-cloud topics; EPick hardware still reads the
D415 under `wrist_mounted_camera`. The Gemini's driver publishes eight distortion
coefficients while labeling them `plumb_bob`; the launch relays its color
CameraInfo through a small adapter that labels the eight-coefficient model
`rational_polynomial` without changing the intrinsics or coefficients, as required
by MoveIt Pro 10.2's calibration input validation.

The 2F driver wrapper publishes `d415_mount_link` to `wrist_orbbec_link` from the
`wrist_orbbec_mount` section in `cell_calibration.yaml`. That section begins as a
temporary estimate based on the former D415 body pose. The 2F-specific [shelf-board
calibration](orbbec_shelf_board_calibration.md) now uses MoveIt Pro 10.2's eye-in-hand
solver, converts its optical-frame result to the Orbbec root mount, and writes a
candidate for explicit review and application. The 2F `Get Wrist Image` and
`Get Wrist Point Cloud` switching subtrees route to the Orbbec color and
color-registered point-cloud streams. The latter depends on the Gemini 305 driver's
color registration setting; verify the live point-cloud dimensions and frame against
the color image before relying on pixel-to-3D projection.

## Why this shape

- **Driver from source, pinned to the release apt had.** The driver is the
  [`OrbbecSDK_ROS2`](../src/external_dependencies/OrbbecSDK_ROS2) submodule on
  `v2-main`, checked out at the `v2.7.6` tag, the same version the apt package was, so
  the launch include and every setting below carry over unchanged. Until 2026-12-08 it
  came from the ROS Jazzy apt repo through
  the `package.xml` `exec_depend` and the `Dockerfile`'s `rosdep install`. With the
  package in `src/`, `rosdep install --ignore-src` no longer installs the apt copy, so
  only a new image drops it; an older image still has it in `/opt/ros`, which is why
  `colcon-defaults.yaml` lists the three Orbbec packages under `allow-overriding`.
  The submodule's own dependencies are installed by that same `rosdep` step, so a
  change of driver branch can need an image rebuild, not just a colcon build. The
  `moveit_pro_orbbec` plan in
  [`hardware_modularity.md`](../src/shelf_stocking/design_docs/hardware_modularity.md)
  assumed apt.
- **`colcon.meta` adds `libcrypto` to the driver's link.** At 2.7.6 (and 2.8.6) upstream's
  CMake finds OpenSSL, which the driver's `utils.cpp` uses for MD5, but never links it,
  so `liborbbec_camera.so` has no `libcrypto` dependency. The ROS buildfarm's GNU ld let
  that through for the apt package; this workspace links with `lld` (the `lld` mixin in
  `colcon-defaults.yaml`), which refuses to link the package's tools against the library
  (`undefined reference due to --no-allow-shlib-undefined: EVP_...`). The workspace-root
  [`colcon.meta`](../colcon.meta) passes `CMAKE_CXX_STANDARD_LIBRARIES=-lcrypto` to that
  one package rather than patching the submodule; colcon reads it from the directory it
  runs in, and appends it to the mixins' CMake args. Later releases link
  `OpenSSL::Crypto` themselves, so drop the entry when the pin moves past them.
- **Upstream `main` cannot drive this camera.** Upstream keeps two lines: `main` (v1,
  OpenNI-era devices and the Gemini 330 family) and `v2-main` (the repo's default
  branch, Orbbec SDK v2). Only `v2-main` knows the Gemini 305: `main`'s device table
  and udev rule have no `2bc5:0840`. This was tried on the IQ10 on 2026-12-08 (`main`
  at 1.5.22, SDK 1.10.37): with the camera enumerated, its `list_devices_node` found
  no devices and the camera node logged only `Device not connected`.
- **Moving the pin past 2.7.6 is not a drop-in.** By 2.10.7 (the release checked) the
  Gemini 305 launch is `gemini_301_series.launch.py`, and it no longer declares
  `color_exposure`, `color_gain` or `enable_color_auto_exposure` (its launch only
  passes declared arguments, so ours would be dropped silently, leaving the camera on
  auto exposure), colour exposure moves to the shared `ir_*` controls in different
  units, the left/right colour switches move to a parameter YAML, and several
  defaults change (time sync, noise filters, colour format).
- **The Orbbec is a 2F-only camera variant.** The established `wrist_mounted_camera`
  contract remains intact for sim and EPick HW. The 2F leaf points its existing
  wrist subtree IDs at the Orbbec topics and attaches the driver's
  `wrist_orbbec_link` below the adapter mount. Its `wrist_camera` xacro arg
  (`orbbec_gemini_305`) drops the RealSense model from the robot description and
  puts a measured collision box on `wrist_orbbec_body_link` instead, because no
  Gemini 305 model is available. The adapter plate and `d415_mount_link` stay, since
  the gripper and the Orbbec mount hang off them.
- **The camera body is its own link, at the same calibrated pose.** The drivers
  launch publishes `d415_mount_link` → `wrist_orbbec_link` as a static transform, so
  a URDF link of that name would give the frame two parents. The box link reads the
  same `wrist_orbbec_mount` section at xacro time, so the two agree after a restart,
  and both move when a new calibration is applied. The box assumes the frame sits on
  the camera's front face, centred on it (x out of the lens, y left, z up): if the
  box sits off the real body in the MoveIt Pro 3D Visualizer while the cloud lines
  up, the frame is off-centre on the body, not the calibration wrong. The 2F SRDF's
  disabled self-collision pairs moved from `wrist_mounted_camera_link` to the box
  link. They were generated for the D415's wider, shorter body, so re-check them if
  the box grows. Removing the D415 frames also leaves the hw-config objectives that
  name them (`Test Wrist Camera Calibration`, the D415 mount conversion) unusable
  under the 2F config. They were already unusable there, because they read D415 topics.
- **The Orbbec mount remains separate from the D415 mount.** `wrist_orbbec_mount`
  is consumed by the 2F driver launch; `wrist_camera_mount` remains owned by the
  D415 xacro and EPick calibration Objectives. Applying a reviewed Orbbec candidate
  writes a plain pose section, after which launch accepts the missing temporary
  marker as calibrated and still checks that the parent is `d415_mount_link`.
- **The scene D415 is unpinned.** The 2F wrapper inherits the empty scene serial
  from `cameras.launch.xml`, which is unambiguous because the scene camera is the
  only D415 attached (see [`camera_naming.md`](camera_naming.md)).
- **Default RGB-D for the 2F config, dual color remains opt-in for other runs.**
  The Orbbec include uses launch arguments rather than the driver's shipped
  `gemini305_dual_color.yaml`, because that YAML wins during parameter merging and
  carries `camera_name: camera` and an empty serial, which would rename frames and
  drop the serial pin. The dual-color preset has no depth, so it is not suitable
  for 2F perception.
- **A watchdog that reboots through the driver, not a relaunch or a USB reset.**
  See the stall note below: the driver's `reboot_device` service is the only
  recovery found that works in place, as the workspace user, without root.
  Where the USB hub keeps resetting, `scripts/monitor_scene_camera.sh` takes
  this job over with faster timing and stops this watchdog while it runs; see
  [`scene_camera_recovery.md`](scene_camera_recovery.md).
- **The `/camera` prefix is pushed in the launch file.** The upstream launch uses
  `camera_name` as both the node name and the namespace, so it cannot take
  `camera/wrist_orbbec`. A `push_ros_namespace` around the include adds it.

## Notes and gotchas

- **About one start in two or three, the camera opens and then sends nothing.**
  The driver logs every stream as enabled and reports no error. `device_status`
  shows frame rates of zero, and the UI shows nothing or a single frame. It
  happens with or without a USB reset before the start, so it is not state left by
  the previous run. Relaunching the node only sometimes clears it. What does clear
  it every time is the driver's `reboot_device` service, which the watchdog calls
  when the watched `camera_info` goes quiet. A start that needed it streams within
  about a minute instead of a few seconds, and the watchdog logs the reboot. As a
  manual alternative, re-enumerating the camera through its sysfs `authorized` file
  also works, but needs root. Check `product` / `serial` in that directory first,
  because other cameras can sit on the same bus. The likely cause is the kernel `uvcvideo`
  driver re-claiming the camera after every reset or node exit, while the SDK's
  libuvc backend has to take each interface back from it. That is a hypothesis.
  The V4L2 backend, which would avoid it, cannot find the camera inside the
  container ("No v4l device found for port ..."), even with its `/dev/video*`
  nodes present.
- **The Orbbec include pins its own `device_type` (and a few others), and that is
  load-bearing.** In ROS 2 launch, `<include>` args and an included file's declared
  defaults stay set for the siblings after it, and the apt `gemini305.launch.py` built the
  node's parameters by reading every argument it declares from the launch context.
  So without the pin it inherits the D415 blocks' `device_type=D415`. The node then
  connects, logs `ob_camera_node_ is nullptr` and `Initialize device cost 0 ms`, and
  the container dies with exit code 11 (segfault). A hand launch of the same include
  works, which hides the cause. Before adding a camera block above the Orbbec one,
  check its arg names against the ones the included Orbbec launch declares. The
  RealSense wrapper's "Parameter 'launch_wrist_orbbec' is not supported" warning is
  the same leak in the other direction, and harmless.
- **Host udev rule required.** The Orbbec SDK opens the camera through
  `/dev/bus/usb` (libusb). Without the vendor rule, that node is `root:root 0664`,
  and the drivers container runs its nodes as the workspace user, so the node
  starts, logs `Device with serial number ... not found` and retries forever,
  much like a missing RealSense serial. A `docker exec` as root works anyway, which
  makes a hand test misleading. **The rule the driver ships
  (`share/orbbec_camera/udev/99-obsensor-libusb.rules`, as of 2.7.6) does not list
  the Gemini 305's product ID (`2bc5:0840`)**, so installing that rule as it is
  changes nothing for this camera. Add a rule for `0840` modelled on its Gemini 330
  lines, in its own file in `/etc/udev/rules.d/`, then reload udev and trigger the
  `2bc5` USB devices, and check `ls -l /dev/bus/usb/<bus>/<dev>` shows `0666`.
  `/dev/bus/usb` is bind-mounted live into the drivers container, so the new mode
  shows up there at once, but a node that started without access keeps logging
  "not found" even though it retries. Restart the stack, or stop only that node's
  `component_container` with SIGINT (the drivers launch does not shut down when it
  exits) and run the `cameras.launch.xml` Orbbec block again as the workspace user.
- **The Default preset's color must not be MJPG, the driver's default.** With
  MJPG, every row of `color/image_raw` arrives rotated by a fixed number of
  columns, the same in every frame, so the image looks like two different views
  side by side with a seam. It is one view: rolling the rows back by the seam
  column gives a clean image. This was once read as "both lenses in one frame".
  The seam column differs by host (well right of centre on the lab Agent PC, a
  quarter of the width on the aarch64 `qc-ubuntu-pr`), and on `qc-ubuntu-pr` the
  depth and point-cloud topics never appeared either. YUYV fixes both, so the
  launch sets it, at the 1280x800 that MJPG used by default (YUYV alone defaults to
  a smaller profile). Where in the SDK or wrapper the MJPG offset comes from is not
  known. A Gemini pick point taken on an MJPG image lands on the wrong part of the
  scene, so treat a 2F-85 run with a seam in the wrist image as invalid.
- **`Failed to get right_color extrinsic` in dual color mode is harmless for the
  images.** Both lenses still stream. It only means the driver publishes no
  left-to-right transform.
- **`scripts/monitor_wrist_orbbec_driver.sh` relaunches whatever Orbbec launch file
  the include names.** It reads the file name from the `find-pkg-share orbbec_camera`
  include in `cameras.launch.xml`, so a change of launch file there needs no change
  in the script.
- **A stale `/dev/shm/orbbec_device_lock` left by a different user** makes the
  next start fail with `Failed to open shared memory`. Delete it. This only happens
  after a hand launch as root.
- **The startup root mount is not trusted until calibrated.** Before applying a
  reviewed solve, the launch publishes the legacy D415-derived estimate. After
  application, restart and verify the Orbbec cloud against the shelf and board in
  the MoveIt Pro 3D Visualizer before relying on wrist-derived 3D poses for grasping.
- **The colored cloud topic and pixel grid are Orbbec-specific.** In the Default
  preset, registration to COLOR is requested and the 2F subtree reads the driver's
  registered cloud output. Confirm on the installed driver that image, camera
  info, cloud organization, and header frame match the projection behavior expected
  by `GetPoseFromPixelCoords` and `GetMasks3DFromMasks2D`.
- **Its depth reads short, about 1.4% at 70 cm.** On 2026-11-17 the cloud on the
  shelf ChArUco board, from the middle-shelf view, came out about a centimetre nearer
  than the board face given by the colour-image calibration solve, the same in
  repeated captures. Both calibrated board poses agree on that face, so the colour
  solve is a fair reference for depth. Everything planned from the wrist cloud
  therefore sits that much nearer the camera than it is. The 2F-85 pre-grasp
  re-alignment sees it: a box face planned too near looks narrower from the
  pre-grasp, and a clean pudding mask measured 10% under its catalog width, which is
  why `Execute Shelf Pick` gives boxes a looser width check than the node's default
  (see the submodule's `two_finger_shelf_approach.md`). The cause is not found
  (depth calibration, or the depth-to-colour registration). Measure it at a second
  distance before correcting for it, to tell an offset from a scale error. The
  registered cloud arrived unorganized (height 1), so pick its points by projecting
  them through the colour `camera_info`, not by pixel index. A glossy board seen at a
  grazing angle gives too noisy a cloud to measure a rack height to the millimetre.
