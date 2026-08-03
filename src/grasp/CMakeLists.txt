cmake_minimum_required(VERSION 3.8)
project(grasp)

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
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(moveit_pose_goal_node src/moveit_pose_goal_node.cpp)
set_target_properties(moveit_pose_goal_node PROPERTIES
    BUILD_RPATH "$ORIGIN"
    INSTALL_RPATH "$ORIGIN;$ORIGIN/../../../demo_msgs/lib;$ORIGIN/../../../piper_msgs/lib"
)

ament_target_dependencies(moveit_pose_goal_node
  rclcpp
  geometry_msgs
  demo_msgs
  moveit_ros_planning_interface
  moveit_core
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
  # piper_control_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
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
