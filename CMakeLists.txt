cmake_minimum_required(VERSION 3.8)
project(capstone_design_tb3_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(capstone_design_interfaces REQUIRED)


set(ROS2_PACKAGES
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  tf2
  tf2_ros
  visualization_msgs
  sensor_msgs
  capstone_design_interfaces)


include_directories(${PROJECT_SOURCE_DIR}/include)

# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

add_executable(tb3_controller
        src/tb3_controller.cpp
        src/tb3_controller_main.cpp
        src/local_path_planning.cpp
        src/global_path_planning.cpp
)
ament_target_dependencies(tb3_controller ${ROS2_PACKAGES})
install(TARGETS tb3_controller
  DESTINATION lib/${PROJECT_NAME})

add_executable(tf_broadcaster
    src/tf_broadcaster.cpp
    src/tf_broadcaster_main.cpp
)
ament_target_dependencies(tf_broadcaster ${ROS2_PACKAGES})
install(TARGETS tf_broadcaster
  DESTINATION lib/${PROJECT_NAME})


#install launch file
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
