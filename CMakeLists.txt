cmake_minimum_required(VERSION 3.5)
project(motion_planner)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(car_msgs REQUIRED)
find_package(new_route_msgs REQUIRED)
find_package(routegoal_msgs REQUIRED)
find_package(adp_core_msgs REQUIRED)
find_package(objects_on_lane_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(no_stop_msgs REQUIRED)
find_package(path_trajectory_msgs REQUIRED)

include_directories(
        include
)

find_package(doctest QUIET)
if(NOT doctest_FOUND)
  include(FetchContent)
  FetchContent_Declare(
      doctest
      GIT_REPOSITORY https://github.com/doctest/doctest.git
      GIT_TAG v2.4.11
  )
  FetchContent_MakeAvailable(doctest)
endif()
enable_testing()
add_executable(test_everything
        tests/IntegrationTest.cpp
)
add_library(
        motion_planner_lib
        src/motion_planner_lib_component.cpp
        include/motion_planner_structs.h
        include/MPACC/MPACC.cpp
        include/MPACC/MPACC.h
        include/MPACC/MPACC_structs.h
        include/Utils.cpp
        include/Utils.h
        include/SubsPubsTimersParams.cpp
        include/SubsPubsTimersParams.h
)

add_executable(motion_planner ${CMAKE_CURRENT_SOURCE_DIR}/src/motion_planner_exec_composition.cpp)
target_link_libraries(
        motion_planner
        motion_planner_lib
)

ament_target_dependencies(motion_planner_lib rclcpp path_trajectory_msgs std_msgs no_stop_msgs visualization_msgs ackermann_msgs car_msgs nav_msgs sensor_msgs geometry_msgs routegoal_msgs new_route_msgs adp_core_msgs objects_on_lane_msgs)

TARGET_LINK_LIBRARIES(motion_planner_lib dl -lboost_system)
target_link_libraries(test_everything PRIVATE motion_planner_lib doctest::doctest)
add_test(NAME test_everything COMMAND test_everything)

install(TARGETS
  motion_planner
  DESTINATION lib/${PROJECT_NAME})

ament_package()