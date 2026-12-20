cmake_minimum_required(VERSION 3.8)
project(edgefirst_msgs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  msg/Box.msg
  msg/CameraFrame.msg
  msg/ControllerStatus.msg
  msg/CostmapStatus.msg
  msg/Date.msg
  msg/Detect.msg
  msg/LidarInfo.msg
  msg/LocalTime.msg
  msg/Mask.msg
  msg/Model.msg
  msg/ModelInfo.msg
  msg/ObstacleTrack.msg
  msg/ObstacleTrackArray.msg
  msg/Passage.msg
  msg/PassageArray.msg
  msg/PlannerStatus.msg
  msg/RadarCube.msg
  msg/RadarInfo.msg
  msg/Reason.msg
  msg/SurfaceGrid.msg
  msg/Target.msg
  msg/Tensor.msg
  msg/TensorPlane.msg
  msg/TensorStamped.msg
  msg/Track.msg
  msg/Vibration.msg
  DEPENDENCIES std_msgs geometry_msgs nav_msgs)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
