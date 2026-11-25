cmake_minimum_required(VERSION 3.22)
project(picknik_009_ur5e_config)

find_package(ament_cmake REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_package(robotiq_description REQUIRED)

install(
  DIRECTORY
    config
    description
    launch
    meshes
    objectives
    test_urdfs
    waypoints
  DESTINATION
    share/${PROJECT_NAME}
)

# Longer 2F-85 finger tips for robotiq_2f85_finger_extension_mm: the upstream tip collision
# meshes stretched along the finger past a cut in the flat pad face, which has no vertices
# between 15 and 47 mm. The lengths here must match the arg's allowed values in
# description/picknik_009_ur5e.urdf.xacro and the sim's in picknik_009_ur5e_2f85_config_sim.
# See design_docs/robotiq_2f85_finger_extensions.md.
set(ROBOTIQ_2F85_FINGER_EXTENSIONS_MM 10 20 30)
set(ROBOTIQ_2F85_TIP_CUT_MM 31)
set(STRETCH_TIP "${CMAKE_CURRENT_SOURCE_DIR}/scripts/stretch_finger_tip_stl.py")
set(UPSTREAM_TIPS "${robotiq_description_DIR}/../meshes/collision/2f_85")
set(LONG_TIPS)
foreach(extension_mm ${ROBOTIQ_2F85_FINGER_EXTENSIONS_MM})
  foreach(side left right)
    set(output "${CMAKE_CURRENT_BINARY_DIR}/long_tips/${side}_finger_tip_${extension_mm}mm.stl")
    add_custom_command(
      OUTPUT "${output}"
      COMMAND
        ${Python3_EXECUTABLE} -I ${STRETCH_TIP}
        "${UPSTREAM_TIPS}/${side}_finger_tip.stl" "${output}"
        --axis z --cut-mm ${ROBOTIQ_2F85_TIP_CUT_MM} --extension-mm ${extension_mm}
      DEPENDS "${STRETCH_TIP}" "${UPSTREAM_TIPS}/${side}_finger_tip.stl"
      COMMENT "Stretching the 2F-85 ${side} finger tip by ${extension_mm} mm"
    )
    list(APPEND LONG_TIPS "${output}")
  endforeach()
endforeach()
add_custom_target(robotiq_2f85_long_tips ALL DEPENDS ${LONG_TIPS})
install(FILES ${LONG_TIPS} DESTINATION share/${PROJECT_NAME}/description/robotiq_2f85/long_tips)
# The 2F-85 sim stretches its MuJoCo tip mesh with the same script.
install(PROGRAMS ${STRETCH_TIP} DESTINATION share/${PROJECT_NAME}/scripts)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
