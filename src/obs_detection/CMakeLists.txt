cmake_minimum_required(VERSION 3.8)
project(obs_detection)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(ackermann_msgs REQUIRED)

add_executable(obs_detection src/obs_detection.cpp)
target_include_directories(obs_detection PRIVATE include)
ament_target_dependencies(obs_detection rclcpp sensor_msgs std_msgs geometry_msgs ackermann_msgs)
install(TARGETS obs_detection DESTINATION lib/${PROJECT_NAME})

add_executable(obs_tester src/obs_tester.cpp)
ament_target_dependencies(obs_tester rclcpp sensor_msgs)
install(TARGETS obs_tester DESTINATION lib/${PROJECT_NAME})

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

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
