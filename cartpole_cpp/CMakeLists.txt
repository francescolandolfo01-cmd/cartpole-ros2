cmake_minimum_required(VERSION 3.8)
project(cartpole_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cartpole_interfaces REQUIRED)
find_package(std_srvs REQUIRED)
add_executable(state_monitor_cpp src/state_monitor.cpp)
add_executable(executor_demo_cpp src/executor_demo.cpp)
ament_target_dependencies(state_monitor_cpp rclcpp std_msgs cartpole_interfaces)
ament_target_dependencies(executor_demo_cpp rclcpp std_srvs cartpole_interfaces)
install(TARGETS state_monitor_cpp DESTINATION lib/${PROJECT_NAME})
install(TARGETS executor_demo_cpp DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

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
