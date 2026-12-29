cmake_minimum_required(VERSION 3.16)
project(unitree_mujoco)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(unitree_go REQUIRED)
find_package(unitree_hg REQUIRED)

find_package(Boost REQUIRED COMPONENTS program_options)
find_package(glfw3 REQUIRED)
find_package(Threads REQUIRED)
find_package(yaml-cpp REQUIRED)

set(interfaces_target ${PROJECT_NAME}_interfaces)
rosidl_generate_interfaces(${interfaces_target}
  "msg/EpisodeStatus.msg"
  "srv/ResetEpisode.srv"
  "srv/StartEpisode.srv"
  DEPENDENCIES builtin_interfaces
  LIBRARY_NAME ${PROJECT_NAME}
)

set(MUJOCO_DIR "${CMAKE_CURRENT_SOURCE_DIR}/simulate/mujoco" CACHE PATH
    "Path to an extracted MuJoCo distribution")
set(MUJOCO_LIBRARY "${MUJOCO_DIR}/lib/libmujoco.so")
if(NOT EXISTS "${MUJOCO_DIR}/include/mujoco/mujoco.h" OR
   NOT EXISTS "${MUJOCO_LIBRARY}")
  message(FATAL_ERROR
    "MuJoCo was not found at ${MUJOCO_DIR}. Set MUJOCO_DIR or create "
    "simulate/mujoco pointing to an extracted MuJoCo distribution.")
endif()
file(STRINGS "${MUJOCO_DIR}/include/mujoco/mujoco.h" MUJOCO_VERSION_HEADER
  REGEX "^#define mjVERSION_HEADER ")
if(NOT MUJOCO_VERSION_HEADER STREQUAL "#define mjVERSION_HEADER 4000000")
  message(FATAL_ERROR "This branch requires MuJoCo 4.0.0; check MUJOCO_DIR.")
endif()

add_executable(unitree_mujoco
  simulate/src/main.cc
  simulate/src/aerial_disturbance.cc
  simulate/src/beam_episode_monitor.cc
  simulate/src/depth_camera.cc
  simulate/src/depth_noise.cc
  simulate/src/episode_manager.cc
  simulate/src/episode_monitor.cc
  simulate/src/inertial_gt.cc
  simulate/src/motor_curve.cc
  simulate/src/payload.cc
  simulate/src/ros2_bridge.cc
  simulate/src/video_recorder.cc
  simulate/src/joystick/joystick.cc
  simulate/src/lodepng/lodepng.cpp
  ${MUJOCO_DIR}/simulate/glfw_adapter.cc
  ${MUJOCO_DIR}/simulate/glfw_dispatch.cc
  ${MUJOCO_DIR}/simulate/platform_ui_adapter.cc
  ${MUJOCO_DIR}/simulate/simulate.cc
)
target_include_directories(unitree_mujoco PRIVATE
  simulate/src
  simulate/src/lodepng
  ${MUJOCO_DIR}/include
  ${MUJOCO_DIR}/simulate
)
ament_target_dependencies(unitree_mujoco
  ament_index_cpp
  builtin_interfaces
  geometry_msgs
  rclcpp
  sensor_msgs
  std_msgs
  tf2_ros
  unitree_go
  unitree_hg
)
target_link_libraries(unitree_mujoco
  ${MUJOCO_LIBRARY}
  Boost::program_options
  glfw
  Threads::Threads
  yaml-cpp::yaml-cpp
)
rosidl_get_typesupport_target(cpp_typesupport_target
  ${interfaces_target} "rosidl_typesupport_cpp")
target_link_libraries(unitree_mujoco "${cpp_typesupport_target}")
set_target_properties(unitree_mujoco PROPERTIES
  BUILD_RPATH "${MUJOCO_DIR}/lib"
  INSTALL_RPATH "$ORIGIN/.."
)

# go2.xml, g1.xml, g1_box_feet.xml, g1/motors.yaml and g1/depth_camera.yaml are not tracked: they come from legged_models on every build.
find_package(Python3 REQUIRED COMPONENTS Interpreter)
add_custom_target(robot_models ALL
  COMMAND Python3::Interpreter
    "${CMAKE_CURRENT_SOURCE_DIR}/robots/build_from_legged_models.py"
  VERBATIM
)

add_executable(jstest
  simulate/src/joystick/jstest.cc
  simulate/src/joystick/joystick.cc
)
target_include_directories(jstest PRIVATE simulate/src/joystick)

if(BUILD_TESTING)
  enable_testing()
  add_executable(scene_smoke test/scene_smoke.cc)
  target_include_directories(scene_smoke PRIVATE simulate/src "${MUJOCO_DIR}/include")
  target_link_libraries(scene_smoke "${MUJOCO_LIBRARY}")
  foreach(robot go2 g1 r1)
    foreach(scene flat terrain bridge trampoline)
      set(bed "")
      set(model ${robot})
      if(scene STREQUAL "trampoline")
        if(robot STREQUAL "r1")
          continue() # its unnamed joint defaults also reach the net, which MuJoCo rejects
        endif()
        set(bed "${CMAKE_CURRENT_SOURCE_DIR}/test/flex_bed.xml")
        if(robot STREQUAL "g1")
          set(model g1_box_feet)
        endif()
      endif()
      add_test(
        NAME "scene_${robot}_${scene}"
        COMMAND scene_smoke
          "${CMAKE_CURRENT_SOURCE_DIR}/robots/${robot}/${model}.xml"
          "${CMAKE_CURRENT_SOURCE_DIR}/scenes/${scene}.xml"
          ${bed}
      )
    endforeach()
  endforeach()

  add_executable(motor_curve_test
    test/motor_curve_test.cc
    simulate/src/motor_curve.cc
  )
  target_include_directories(motor_curve_test PRIVATE
    simulate/src
    "${MUJOCO_DIR}/include"
  )
  target_link_libraries(motor_curve_test
    "${MUJOCO_LIBRARY}"
    Boost::program_options
    yaml-cpp::yaml-cpp
  )
  add_test(
    NAME motor_curve_test
    COMMAND motor_curve_test
      "${CMAKE_CURRENT_SOURCE_DIR}"
      "${CMAKE_CURRENT_SOURCE_DIR}/simulate/config/go2.yaml"
      "${CMAKE_CURRENT_SOURCE_DIR}/test/flex_bed.xml"
  )

  add_executable(motor_curve_g1_test
    test/motor_curve_g1_test.cc
    simulate/src/motor_curve.cc
  )
  target_include_directories(motor_curve_g1_test PRIVATE
    simulate/src
    "${MUJOCO_DIR}/include"
  )
  target_link_libraries(motor_curve_g1_test
    "${MUJOCO_LIBRARY}"
    Boost::program_options
    yaml-cpp::yaml-cpp
  )
  add_test(
    NAME motor_curve_g1_test
    COMMAND motor_curve_g1_test "${CMAKE_CURRENT_SOURCE_DIR}"
  )

  add_executable(aerial_disturbance_test
    test/aerial_disturbance_test.cc
    simulate/src/aerial_disturbance.cc
  )
  target_include_directories(aerial_disturbance_test PRIVATE
    simulate/src
    "${MUJOCO_DIR}/include"
  )
  target_link_libraries(aerial_disturbance_test
    "${MUJOCO_LIBRARY}"
    Boost::program_options
    yaml-cpp::yaml-cpp
  )
  add_test(
    NAME aerial_disturbance_test
    COMMAND aerial_disturbance_test
      "${CMAKE_CURRENT_SOURCE_DIR}"
      "${CMAKE_CURRENT_SOURCE_DIR}/simulate/config/go2.yaml"
      "${CMAKE_CURRENT_SOURCE_DIR}/test/flex_bed.xml"
  )
endif()

install(TARGETS unitree_mujoco jstest
  DESTINATION lib/${PROJECT_NAME}
)
install(FILES
  simulate/config.yaml
  simulate/config/go2.yaml
  simulate/config/eval_beam.yaml
  simulate/config/eval_go2.yaml
  simulate/camera_profiles.yaml
  DESTINATION share/${PROJECT_NAME}/config
)
install(DIRECTORY robots scenes
  DESTINATION share/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime)

get_filename_component(MUJOCO_LIBRARY_REAL "${MUJOCO_LIBRARY}" REALPATH)
install(FILES "${MUJOCO_LIBRARY_REAL}" DESTINATION lib)
# Remove plugins left by older distributions before installing the current set.
install(CODE "file(REMOVE_RECURSE \"\$ENV{DESTDIR}\${CMAKE_INSTALL_PREFIX}/lib/${PROJECT_NAME}/mujoco_plugin\")")
install(DIRECTORY "${MUJOCO_DIR}/bin/mujoco_plugin/"
  DESTINATION lib/${PROJECT_NAME}/mujoco_plugin
  FILES_MATCHING PATTERN "*.so"
)

ament_package()
