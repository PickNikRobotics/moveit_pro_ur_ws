# Sim 2F85

## At a glance

[`picknik_009_ur5e_2f85_config_sim`](../src/picknik_009_ur5e_2f85_config_sim/config/config.yaml) is the UR5e 009 2F-85 cell in MuJoCo, with the camera colour path traced by Nyx. It is a leaf of [`picknik_009_ur5e_2f85_hw_config`](../src/picknik_009_ur5e_2f85_hw_config/config/config.yaml): it keeps that config's SRDF, Objectives and gripper adapter and overrides only what talks to hardware. Run it with `moveit_pro run -c picknik_009_ur5e_2f85_config_sim`.

The scene ([`mjcf/scene.xml`](../src/picknik_009_ur5e_2f85_config_sim/mjcf/scene.xml)) has three parts:

- **The robot.** [`robot_description.xml`](../src/picknik_009_ur5e_2f85_config_sim/mjcf/assets/robot_description.xml) is the EPick sim's UR5e with its EPick swapped for the MuJoCo Menagerie 2F-85. The 2F-85 model, its contact exclusions, its four-bar linkage constraints and its grip-force tuning come from the shelf_stocking_ws soup-righting sim (`feat-reach-single-2f85`, commits by "Baymax (Hermes)"). The wrist D415 is replaced by the Orbbec Gemini 305 at the calibrated `wrist_orbbec_mount`.
- **The room.** [`room.xml`](../src/picknik_009_ur5e_2f85_config_sim/mjcf/assets/room.xml), the stand and the materials are the EPick sim's (see [`sim_visuals.md`](sim_visuals.md)), without the table, the 80/20 workcell and the camera plate over the bin, none of which the 2F-85 cell has.
- **The cell.** [`scripts/generate_cell_mjcf.py`](../src/picknik_009_ur5e_2f85_config_sim/scripts/generate_cell_mjcf.py) generates it at build time from `cell_calibration.yaml` and `board_offsets.yaml`. It holds:
  - the shelving with its three racks, and decorative copies of the shelving either side;
  - the calibrated bin with its two paper bags, standing on a steel cart;
  - the stand-corner pole and its camera plate, and the scene D415;
  - the products on the racks, and the keyframe that starts them there.

## Why this shape

- **A leaf of the 2F-85 hardware config, not of the EPick sim.** A child config can replace a parent's Objective library but never remove one, so a chain through the EPick sim would list the suction Objectives (see [`end_effector_variants.md`](end_effector_variants.md)). Based on the hardware leaf, the sim gets the 2F-85 `Load Calibrated Scene`, `Calibrated Bag`, `Open Gripper` / `Close Gripper`, the favourites and the 2F-85 adapter for free, and loads no Objective library of its own. Its `config.yaml` replaces three things:
  - the drivers launch, so no real camera driver starts;
  - a few `urdf_params`, which Pro merges into the inherited list by key;
  - the controllers (no UR GPIO controller, MuJoCo stall settings for the gripper, the sim's looser path tolerance; see [`sim_vs_hw_controller_tolerances.md`](sim_vs_hw_controller_tolerances.md)).
- **The sim publishes the hardware's camera topics.** The `<sensor>` blocks in [`ur_mujoco_ros2_control.xacro`](../src/picknik_009_ur5e_2f85_config_sim/urdf/ur_mujoco_ros2_control.xacro) give the scene D415 the RealSense layout and the wrist camera the Orbbec layout, including `depth_registered/points`. So the inherited `Get Bin …` and `Get Wrist …` subtrees work unchanged, and the sim needs none of its own.
- **The cell comes from the same calibration files as the planning scene.** The generator repeats the placement in the 2F-85 `Load Calibrated Scene`, `Calibrated Bag` and `Add Calibrated Paper Bag`, and in the base `Place Shelving From Wall Board`. The racks are the planning scene's `chunky_shelf_only` mesh. So a pose the planner computes on a rack or in a bag is where MuJoCo has the surface.
- **The bin stands on a steel cart, not the table.** The cart is sim only: the planning scene still adds the larger table box, so it stays conservative around the cart. The bin's floor top is the calibrated floor height, and the cart's top sits under the bin floor. The cart top stops short of the stand-corner pole, which is a few centimetres in front of the bin.
- **Assets are shared, not copied.** Textures, the room, product meshes and the UR5e visual meshes are the EPick sim's, loaded by `package://picknik_009_ur5e_config_sim/...`. Only the 2F-85 meshes are copied into this package. They are Menagerie's `robotiq_2f85` meshes under URDF link names, with their licence beside them and an entry in the workspace `NOTICE`.
- **The shared description picks the MuJoCo block by package.** [`picknik_009_ur5e.urdf.xacro`](../src/picknik_009_ur5e_config/description/picknik_009_ur5e.urdf.xacro) gained a `mujoco_sim_package` arg that selects which sim's `ur_mujoco_ros2_control.xacro` is included. Under MuJoCo, the 2F-85 macro's own `ros2_control` block (robotiq_driver or mock) is left out, because MujocoSystem exports the knuckle from the same-named MJCF actuator. Every other config's description is unchanged by this.
- **Nyx owns the colour, MuJoCo the rest.** MuJoCo still renders depth and the point clouds. Under Nyx, MuJoCo's colour publishers are switched off (`color_enabled`), and one Nyx node per camera publishes path-traced colour and `camera_info` on the same topics, mirroring MuJoCo's state from the qpos snapshots it publishes. So perception, the Trainer and the panes see path-traced frames without knowing a second renderer exists.

```mermaid
flowchart LR
  cal[cell_calibration.yaml<br/>board_offsets.yaml] -- package build --> gen[generate_cell_mjcf.py]
  gen --> mjcf[installed mjcf/scene.xml]
  mjcf --> mj[MujocoSystem<br/>physics, depth, points]
  mj -- /mujoco/qpos_stamped --> nyx[nyx_camera_* nodes<br/>one per camera]
  mjcf -- stack start, only if changed --> exp[nyx export] --> scene[(USER_WS/.nyx_scenes)]
  scene --> nyx
  nyx -- color/image_raw, color/camera_info --> topics[/camera/&lt;name&gt;/...]
  mj -- depth, points --> topics
```

- **Nyx is started by the sim's drivers launch.** [`launch/sim_drivers.launch.py`](../src/picknik_009_ur5e_2f85_config_sim/launch/sim_drivers.launch.py) runs in the drivers container, next to MuJoCo. It first exports the Nyx scene to `$USER_WS/.nyx_scenes/<package>` (ignored by git), and only when the installed MJCF changed. Then it starts one node per camera, remapped onto the hardware topic names.
- **Both Nyx tools run through [`nyx_with_package_uri.py`](../src/picknik_009_ur5e_2f85_config_sim/scripts/nyx_with_package_uri.py).** They load the MJCF with Python MuJoCo, which opens only plain file paths. MoveIt Pro's C++ MuJoCo loads the `mujoco_package_uri` resource provider, and this scene, like the EPick sim, names files by `package://`. The wrapper loads the same provider and then calls the tool's own `main()`. It also holds the export staleness check.
- **The Nyx runtime is installed by the workspace [`Dockerfile`](../Dockerfile).** The Pro image ships `picknik_nyx_renderer` but not its Python runtime (`gs_nyx` and a CUDA build of torch). The `base` stage installs them with the step from the renderer's README, so the pins match the installed Pro. See [`moveit_pro_10_build.md`](moveit_pro_10_build.md).

## Notes and gotchas

- **`MOVEIT_PRO_CAMERA_RENDERER` switches the renderer, and both halves read it.** The xacro reads it to decide whether MuJoCo publishes colour; the drivers launch reads it to decide whether Nyx nodes start. Values:
  - `nyx`, or unset: this config's default.
  - `opengl` (or `mujoco`): MuJoCo's own colour, no Nyx.
  - `both`: Nyx beside MuJoCo, under `/camera/<name>/nyx/color/`.

  Anything else fails the description. Set it in the shell before `moveit_pro run`; the installed compose file passes it into the containers.
- **On an image built before the `Dockerfile` step, `nyx` leaves the colour topics dead.** MuJoCo has stopped publishing colour, and the Nyx nodes exit naming the missing wheel. Rebuild the image, or run with `MOVEIT_PRO_CAMERA_RENDERER=opengl`.
- **Under `opengl` the scene is dim.** The lights were balanced for Nyx (see [`sim_visuals.md`](sim_visuals.md)). If sim perception is tuned under one renderer, re-check it under the other.
- **The export check watches only the MJCF's XML.** A change to a texture or mesh that keeps its file name, in this package or the EPick sim, is not seen. Delete `$USER_WS/.nyx_scenes/picknik_009_ur5e_2f85_config_sim` after one.
- **Recalibrating moves the sim only after a package build.** The cell, the wrist camera mount and the keyframe are generated by CMake from the calibration files. `moveit_pro build user_workspace --colcon-args "--packages-select picknik_009_ur5e_2f85_config_sim"` is enough, then a stack restart, which also re-exports Nyx.
- **The generator mirrors the BT placement, so the two change together.** That covers:
  - the bin and paper bag dimensions and offsets from `Calibrated Bag` / `Add Calibrated Paper Bag`;
  - the pole and plate poses from `Load Calibrated Scene`;
  - the rack offsets from `Place Shelving From Wall Board`.

  The generator's docstring names the sources. A change to any of them that is not repeated in the generator puts MuJoCo's surfaces where the planner does not expect them.
- **The paper bags differ from the planning scene on purpose.** Every sim bag wall is paper thickness; the planning scene thickens the robot-side wall as a planner margin. The sim bin and bags also have floors, which the planning scene leaves out because the table is its floor.
- **The keyframe must list every joint.** MuJoCo 3.6 accepts a keyframe shorter than the model's `qpos` but fills the rest with zeros and identity quaternions, which puts every product at the world origin. The generator therefore writes the arm pose, the 2F-85's joints and one free joint per product in body order. It needs its gripper joint count and its arm pose to stay in step with `robot_description.xml` and the xacro's `initial_value` entries.
- **The middle rack holds one of each shopping-list product, 2 in apart.** Soup, pringles, mustard, jello and pudding stand in the real cell's order, edge to edge `DEFAULT_GAP_MM` apart in the `default` keyframe (the `gap_<N>mm` keyframes pack them closer), so one demo run is one pick of each. The pringles can is the Pringles tube from `moveit_pro_flexiv_ws`'s `rizon10s_sim`, made by `pringles/generate_pringles.py` from the catalog photo: a plain cylinder with the real label unwrapped onto its front half, which reads far better in the cameras than YCB's scanned chips can, whose texture warps around the scan. It collides as a cylinder at the catalog size.
- **The pickable pudding is narrowed to the catalog's width.** The YCB pudding box is a larger box than the cell's: about 110 mm across its face against the 70 mm `exemplars.yaml` gives, and the planner sizes its box and finger clearance from the catalog. The full-size model was wider than the 2F-85's stroke, so every sim pudding pick drove the fingers into it and shoved the column back while the planner saw clearance. `product_assets.xml` holds a copy of the mesh scaled along its face width only, and the generator's collision box and shelf extent match it. The decorative shelved puddings keep the original mesh. The soup and jello models match their catalog sizes.
- **The arm joints need their armature.** The arm's position servos are stiff, and the wrist joints turn little more than the gripper, so without the UR5e's reflected motor inertia (`armature`, as in the Menagerie model) the servo is unstable at this timestep: `wrist_3` rang continuously about half a degree, slamming its torque limit, which showed as a wiggling end effector, a wrist force/torque reading swinging by tens of newtons (which the admittance controller acts on), and products shaken out of the grip. Removing the armature, or making the servos stiffer, brings it back; check a held pose for ringing after either.
- **The pads' torsional friction is raised, within a limit.** A tall product gripped low, like the mustard at its catalog grasp height, touches each pad roughly along a line, so with MuJoCo's default torsional friction nothing stops it spinning about the axis between the pads; during the demo's fast carry it pivoted out of the fingers and was flung off. The real silicone pads grip a patch. The value in `robot_description.xml` is a compromise: too high, and cans cling to the open fingers on release. Re-check a release after changing it.
- **The pickable mustard is narrowed the same way.** The YCB bottle is also French's, but an older, wider bottle than the cell's: about 96 mm across its face, wider than the 2F-85's stroke, where a wrist capture of the cell's squeeze bottle (sized against the pringles beside it, not measured) gives about 62 mm. At full size the open fingers hit its sides on the way in and pushed the whole column back, tipping the bottles behind and, falling, the soup beside them. Its visual and collision meshes are scaled along the face width only, and the generator's shelf extent matches. Measure the real bottle and adjust the scale if picks of it differ between sim and hardware; the catalog's mustard size is its narrowest part, not its width.
- **`sim_zero_ftsensor.py` stands in for the UR wrist-sensor zero.** The sim has no `io_and_status_controller`, so `/io_and_status_controller/zero_ftsensor` did not exist and every caller failed there: Gentle Bag skipped its descent and released the product at the bag rim, so a sim cycle left out one of the slowest phases of a real one, and the grasp check by weight could not run. The drivers launch starts a node that answers the service with success, whatever the renderer. That is enough because every caller zeroes the admittance controller's own reading right after, and that reading is what the contact threshold uses.
- **Product rest heights were measured once.** Each product's resting height in its label-forward orientation came from its collision geometry and is a constant in the generator. Re-measure it if a product's geoms or orientation change.
- **Every camera renders at one size.** MujocoSystem refuses to initialise the hardware (so there is no `ros2_control`, and the UI shows no robot) unless every non-lidar camera's `resolution` equals the MJCF's `<visual><global offwidth offheight>`. So all three cameras share the wrist Orbbec's colour resolution, set in `robot_description.xml`, and a camera added at another size breaks the stack at startup, not the build.
- **Only the wrist Orbbec's intrinsics are measured.** Its field of view comes from a real Gemini 305 colour `camera_info` (the source is in the generator's comment). The scene D415 renders at the shared size rather than its own colour resolution and aspect, with the EPick sim's horizontal field of view; replace it with a hardware `camera_info`. Both render as pinholes. The real Gemini's colour image carries strong rational-polynomial distortion that the sim does not reproduce, so the sim's `camera_info` has none, and an undistorted pixel ray is what agrees between the two.
- **Two smaller camera differences from the hardware.**
  - The sim's image frame is `<camera>_optical_frame` (a MuJoCo site, published to TF by MujocoSystem), not the driver's `..._color_optical_frame`. Only the hardware-only calibration Objectives name the driver's frames.
  - The sim's Orbbec cloud is organized; the real one is not.
- **Nyx's `camera_info` sits half a pixel from MuJoCo's depth.** At the same resolution, Nyx puts the principal point at the image centre and MuJoCo's depth puts it half a pixel off (the renderer's README). Depth and the colour `camera_info` therefore disagree by that much under Nyx.
- **The EPick sim's HDR environment map is not used.** Nyx in this Pro version builds its environment from the MJCF skybox. The `<custom>` HDR block in the EPick sim's `scene.xml` is for a later Nyx, and this scene does not carry it.
- **Calibrated kinematics are off.** The MJCF arm is the nominal UR5e, so the hardware leaf's `use_calibrated_kinematics` is overridden; with it on, the URDF and MuJoCo would disagree about the arm.
- **The sim MJCF must be valid XML.** MuJoCo's parser accepts `--` inside a comment and the prettier pre-commit hook does not; the EPick sim's files had them until this change.
