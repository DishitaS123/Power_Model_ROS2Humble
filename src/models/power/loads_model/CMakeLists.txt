cmake_minimum_required(VERSION 3.8)
project(loads_model)

set(CMAKE_BUILD_TYPE Debug)

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++17")
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS 1)

set(LOADS_NODE_NAME "loads")
set(SOLAR_NODE_NAME "solar")

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED) #remoove if not needed

include_directories(
    ${PROJECT_SOURCE_DIR}/include
)

add_executable(
    ${LOADS_NODE_NAME}
    src/main.cpp
    src/loads.cpp
    src/solar.cpp
    src/test_load_node.cpp
)

ament_target_dependencies(
    ${LOADS_NODE_NAME}
    rclcpp
    sensor_msgs
)


install(
    DIRECTORY
    launch
    DESTINATION share/${PROJECT_NAME})

install(
    TARGETS ${LOADS_NODE_NAME}
    DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)

  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

endif()

if(BUILD_TESTING)
  find_package(ament_cmake_gmock REQUIRED)
  ament_add_gmock(${PROJECT_NAME}_test_loads_gmock
    gtests/test_loads.cpp
    src/loads.cpp
  )
  target_include_directories(${PROJECT_NAME}_test_loads_gmock PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )
  target_include_directories(${PROJECT_NAME}_test_loads_gmock PUBLIC
    src/
  )
  ament_target_dependencies(${PROJECT_NAME}_test_loads_gmock
    rclcpp
    sensor_msgs
  )

endif()
ament_package()