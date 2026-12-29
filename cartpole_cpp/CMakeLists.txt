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
find_package(Eigen3 REQUIRED)

add_executable(plant_sim_cpp src/plant_sim.cpp)
target_include_directories(plant_sim_cpp PRIVATE $ENV{HOME}/control-core/include)
target_link_libraries(plant_sim_cpp Eigen3::Eigen)
ament_target_dependencies(plant_sim_cpp rclcpp std_msgs cartpole_interfaces)

add_executable(lqr_controller_cpp src/lqr_controller.cpp)
target_include_directories(lqr_controller_cpp PRIVATE $ENV{HOME}/control-core/include)
target_link_libraries(lqr_controller_cpp Eigen3::Eigen)
ament_target_dependencies(lqr_controller_cpp rclcpp std_msgs cartpole_interfaces)

install(TARGETS plant_sim_cpp lqr_controller_cpp DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  # lo disattiviamo, perché il tuo stile è quello di clang-format (control-core) e i due formattatori non sono d'accordo tra loro.
  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_uncrustify_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_lqr_gain test/test_lqr_gain.cpp)
  target_include_directories(test_lqr_gain PRIVATE $ENV{HOME}/control-core/include)
  target_link_libraries(test_lqr_gain Eigen3::Eigen)
endif()

ament_package()
