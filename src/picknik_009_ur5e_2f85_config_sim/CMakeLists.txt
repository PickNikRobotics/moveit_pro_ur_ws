cmake_minimum_required(VERSION 3.22)
project(picknik_009_ur5e_2f85_config_sim)

find_package(ament_cmake REQUIRED)
find_package(picknik_009_ur5e_config REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

# The cell (shelving, bin, paper bags, cart, pole, scene camera), the wrist Orbbec mount and
# the keyframe follow the calibration files. See design_docs/sim_2f85.md.
set(CALIBRATION_DIR "${picknik_009_ur5e_config_DIR}/../objectives/calibration")
set(GENERATED
  "${CMAKE_CURRENT_BINARY_DIR}/cell_scene.xml"
  "${CMAKE_CURRENT_BINARY_DIR}/wrist_orbbec.xml"
  "${CMAKE_CURRENT_BINARY_DIR}/keyframes.xml"
)
add_custom_command(
  OUTPUT ${GENERATED}
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/scripts/generate_cell_mjcf.py
    ${CALIBRATION_DIR}/cell_calibration.yaml
    ${CALIBRATION_DIR}/board_offsets.yaml
    ${CMAKE_CURRENT_BINARY_DIR}
  DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/scripts/generate_cell_mjcf.py
    ${CALIBRATION_DIR}/cell_calibration.yaml
    ${CALIBRATION_DIR}/board_offsets.yaml
  COMMENT "Generating the 2F-85 cell MuJoCo scene"
)
add_custom_target(cell_scene ALL DEPENDS ${GENERATED})

# Longer finger tips (robotiq_2f85_finger_extension_mm): the menagerie tip mesh stretched past a
# vertex-free band at 31.45 mm, and a robot description and scene per length. The lengths must
# match picknik_009_ur5e_config's. See design_docs/robotiq_2f85_finger_extensions.md.
set(ROBOTIQ_2F85_FINGER_EXTENSIONS_MM 10 20 30)
set(STRETCH_TIP "${picknik_009_ur5e_config_DIR}/../scripts/stretch_finger_tip_stl.py")
set(MJCF_SOURCE "${CMAKE_CURRENT_SOURCE_DIR}/mjcf")
set(FINGER_DIR "${CMAKE_CURRENT_BINARY_DIR}/finger_variants")
set(FINGER_TIPS)
set(FINGER_DESCRIPTIONS)
set(FINGER_SCENES)
foreach(extension_mm ${ROBOTIQ_2F85_FINGER_EXTENSIONS_MM})
  set(tip "${FINGER_DIR}/assets/robotiq_2f85/finger_tip_link_${extension_mm}mm.stl")
  add_custom_command(
    OUTPUT "${tip}"
    COMMAND
      ${Python3_EXECUTABLE} -I ${STRETCH_TIP}
      "${MJCF_SOURCE}/assets/robotiq_2f85/finger_tip_link.stl" "${tip}"
      --axis z --cut-mm 31.45 --extension-mm ${extension_mm} --scale 0.001
    DEPENDS "${STRETCH_TIP}" "${MJCF_SOURCE}/assets/robotiq_2f85/finger_tip_link.stl"
    COMMENT "Stretching the 2F-85 sim finger tip by ${extension_mm} mm"
  )
  list(APPEND FINGER_TIPS "${tip}")
  list(APPEND FINGER_DESCRIPTIONS "${FINGER_DIR}/assets/robot_description_tips${extension_mm}mm.xml")
  list(APPEND FINGER_SCENES "${FINGER_DIR}/scene_tips${extension_mm}mm.xml")
endforeach()
add_custom_command(
  OUTPUT ${FINGER_DESCRIPTIONS} ${FINGER_SCENES}
  COMMAND
    ${Python3_EXECUTABLE} -I
    ${CMAKE_CURRENT_SOURCE_DIR}/scripts/generate_finger_variants.py
    "${MJCF_SOURCE}/assets/robot_description.xml"
    "${MJCF_SOURCE}/scene.xml"
    "${FINGER_DIR}"
    ${ROBOTIQ_2F85_FINGER_EXTENSIONS_MM}
  DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/scripts/generate_finger_variants.py
    "${MJCF_SOURCE}/assets/robot_description.xml"
    "${MJCF_SOURCE}/scene.xml"
  COMMENT "Generating the 2F-85 sim longer-finger-tip scenes"
)
add_custom_target(finger_variants ALL DEPENDS ${FINGER_TIPS} ${FINGER_DESCRIPTIONS} ${FINGER_SCENES})
install(FILES ${FINGER_TIPS} DESTINATION share/${PROJECT_NAME}/mjcf/assets/robotiq_2f85)
install(FILES ${FINGER_DESCRIPTIONS} DESTINATION share/${PROJECT_NAME}/mjcf/assets)
install(FILES ${FINGER_SCENES} DESTINATION share/${PROJECT_NAME}/mjcf)

install(
  FILES
    "${CMAKE_CURRENT_BINARY_DIR}/cell_scene.xml"
    "${CMAKE_CURRENT_BINARY_DIR}/wrist_orbbec.xml"
  DESTINATION share/${PROJECT_NAME}/mjcf/assets
)
install(
  FILES "${CMAKE_CURRENT_BINARY_DIR}/keyframes.xml"
  DESTINATION share/${PROJECT_NAME}/mjcf
)
install(
  DIRECTORY
    config
    launch
    mjcf
    objectives
    urdf
  DESTINATION
    share/${PROJECT_NAME}
)
install(
  PROGRAMS
    scripts/nyx_with_package_uri.py
    scripts/sim_zero_ftsensor.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
