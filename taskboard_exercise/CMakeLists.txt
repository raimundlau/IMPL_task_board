cmake_minimum_required(VERSION 3.8)
project(taskboard_exercise)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 1. FIND DEPENDENCIES
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)  
find_package(cv_bridge REQUIRED)
find_package(controller_interface REQUIRED) 
find_package(franka_semantic_components REQUIRED) 
find_package(franka_example_controllers REQUIRED) 
find_package(Eigen3 REQUIRED) 
find_package(pluginlib REQUIRED) 
find_package(std_srvs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)

# # 2. INCLUDE DIRECTORIES
include_directories(include)

# 3. CREATE THE LIBRARY (This is NOT an executable)
add_library(taskboard_exercise SHARED
  src/cartesian_pose_controller.cpp
)

target_include_directories(taskboard_exercise PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include/>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
# 4. LINK LIBRARIES
# Use ament_target_dependencies for ROS packages to handle include paths automatically
target_link_libraries(taskboard_exercise
  PUBLIC
  Eigen3::Eigen
)

ament_target_dependencies(taskboard_exercise 
  PUBLIC
  franka_semantic_components 
  geometry_msgs 
  std_srvs
  std_msgs
  controller_interface 
  franka_example_controllers)

# 5. PLUGIN REGISTRATION
# This links your C++ class to the XML description
pluginlib_export_plugin_description_file(
  controller_interface taskboard_exercise.xml
)

# 6. INSTALLATION
install(
  TARGETS taskboard_exercise
  DESTINATION lib
)

install(
  DIRECTORY include/taskboard_exercise
  DESTINATION include/taskboard_exercise
)

install(
  FILES taskboard_exercise.xml
  DESTINATION share/${PROJECT_NAME}
)

# Install Python scripts (Note: Ensure the folder is named 'scripts')
install(PROGRAMS
  scripts/coordinate_extraction_ros.py
  scripts/mock_camera_publisher.py
  scripts/mock_camera_publisher_pointcloud.py
  scripts/position_control_action.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY data/
        launch
        config
        description
        DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
