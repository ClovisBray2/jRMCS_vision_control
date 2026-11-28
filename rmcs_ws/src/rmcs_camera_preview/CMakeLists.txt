cmake_minimum_required(VERSION 3.22)
project(rmcs_camera_preview)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_BUILD_TYPE "Release")
add_compile_options(-Wall -Wextra -Wpedantic -O3)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rmcs_executor REQUIRED)
find_package(rmcs_msgs REQUIRED)

add_library(
    rmcs_camera_preview_component
    SHARED
    src/camera_preview.cpp
)
target_include_directories(
    rmcs_camera_preview_component
    PRIVATE
    ${rmcs_executor_INCLUDE_DIRS}
    ${rmcs_msgs_INCLUDE_DIRS}
    ${rclcpp_INCLUDE_DIRS}
    ${sensor_msgs_INCLUDE_DIRS}
    ${pluginlib_INCLUDE_DIRS}
)
target_link_libraries(
    rmcs_camera_preview_component
    rclcpp::rclcpp
    ${sensor_msgs_LIBRARIES}
    ${pluginlib_LIBRARIES}
    ${rmcs_executor_LIBRARIES}
)

install(
    TARGETS
    rmcs_camera_preview_component
    DESTINATION
    lib/
)

## plugins for rmcs_executor
pluginlib_export_plugin_description_file(
    rmcs_executor plugins.xml
)

ament_export_dependencies(rclcpp sensor_msgs pluginlib rmcs_executor rmcs_msgs)
ament_package()
