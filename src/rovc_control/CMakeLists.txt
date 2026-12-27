cmake_minimum_required(VERSION 3.8)
project(rovc_control)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)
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
add_library(rovc_control_core
    src/thruster_allocator.cpp
    src/motor_model.cpp
    src/attitude_controller.cpp
    src/depth_controller.cpp
)
target_include_directories(rovc_control_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(rovc_control_core PUBLIC
    Eigen3::Eigen
)

add_executable(test_allocator
    test/test_allocator.cpp
)

add_executable(controller_node
    src/controller_node.cpp
)

ament_target_dependencies(controller_node
    rclcpp
    nav_msgs
    std_msgs
    sensor_msgs

)

target_link_libraries(test_allocator PRIVATE
    rovc_control_core
)

target_link_libraries(controller_node
    rovc_control_core
)
add_executable(test_attitude
    test/test_attitude.cpp
)

target_link_libraries(test_attitude PRIVATE
    rovc_control_core
)

install(TARGETS
    test_allocator
    controller_node
    test_attitude
    DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()