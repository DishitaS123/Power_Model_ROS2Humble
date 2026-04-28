cmake_minimum_required(VERSION 3.8)
project(battery_model)

set(CMAKE_BUILD_TYPE Debug)

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++17")
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS 1)

set(NODE_NAME "battery")

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)

find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)


include_directories(
    ${PROJECT_SOURCE_DIR}/include
)

add_executable(
    ${NODE_NAME}
    src/main.cpp
    src/battery.cpp
    src/battery_helper.cpp
    faults/faults.cpp
    faults/power_rails_node.cpp
)

ament_target_dependencies(
    ${NODE_NAME}
    rclcpp
    sensor_msgs
)

install(
    DIRECTORY
    launch
    DESTINATION share/${PROJECT_NAME})

install(
    TARGETS ${NODE_NAME}
    DESTINATION lib/${PROJECT_NAME})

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


if(BUILD_TESTING)
  find_package(ament_cmake_gmock REQUIRED)
  ament_add_gmock(${PROJECT_NAME}_test_battery_gmock
    gtests/test_battery.cpp
    src/battery.cpp
    src/battery_helper.cpp
  )
  target_include_directories(${PROJECT_NAME}_test_battery_gmock PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )
  target_include_directories(${PROJECT_NAME}_test_battery_gmock PUBLIC
    src/
  )
  ament_target_dependencies(${PROJECT_NAME}_test_battery_gmock
    rclcpp
    sensor_msgs
    std_msgs
  )
endif()

ament_package()
