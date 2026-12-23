cmake_minimum_required(VERSION 3.8)
project(grasp)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(demo_msgs REQUIRED)
find_package(piper_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_common REQUIRED)
find_package(moveit_core REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(std_srvs REQUIRED)
find_package(vision_test_msgs REQUIRED)

add_executable(moveit_pose_goal_node src/moveit_pose_goal_node.cpp)
set_target_properties(moveit_pose_goal_node PROPERTIES
    BUILD_RPATH "$ORIGIN"
    INSTALL_RPATH "$ORIGIN;$ORIGIN/../../../demo_msgs/lib;$ORIGIN/../../../piper_msgs/lib"
)

ament_target_dependencies(moveit_pose_goal_node
  rclcpp
  sensor_msgs
  geometry_msgs
  std_msgs
  std_srvs
  demo_msgs
  moveit_ros_planning_interface
  moveit_core
)

add_executable(hand_eye_calibration_node src/hand_eye_calibration_node.cpp)
ament_target_dependencies(hand_eye_calibration_node
  rclcpp
  geometry_msgs
  sensor_msgs
  std_msgs
  cv_bridge
)
target_include_directories(hand_eye_calibration_node PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(hand_eye_calibration_node ${OpenCV_LIBRARIES} yaml-cpp)
target_compile_definitions(hand_eye_calibration_node PRIVATE
  GRASP_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
)

add_executable(camera_target_transform_node src/camera_target_transform_node.cpp)
ament_target_dependencies(camera_target_transform_node
  rclcpp
  geometry_msgs
  std_msgs
  std_srvs
  demo_msgs
  vision_test_msgs
)
target_include_directories(camera_target_transform_node PRIVATE ${EIGEN3_INCLUDE_DIRS})
target_link_libraries(camera_target_transform_node yaml-cpp Eigen3::Eigen)
target_compile_definitions(camera_target_transform_node PRIVATE
  GRASP_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
)




# add_executable(piper_control_node src/piper_control_node.cpp)
# set_target_properties(piper_control_node PROPERTIES
#     BUILD_RPATH "$ORIGIN"
#     INSTALL_RPATH "$ORIGIN;$ORIGIN/../../../demo_msgs/lib;$ORIGIN/../../../piper_msgs/lib"
# )
# ament_target_dependencies(piper_control_node
#   rclcpp
#   geometry_msgs
#   tf2
#   tf2_geometry_msgs
#   demo_msgs
#   piper_msgs
# )

install(TARGETS
  ${DEMO_LIBS}
  moveit_pose_goal_node
  hand_eye_calibration_node
  camera_target_transform_node
  # piper_control_node
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS scripts/hand_eye_view.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME hand_eye_view)

install(DIRECTORY launch config meshes
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL)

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
