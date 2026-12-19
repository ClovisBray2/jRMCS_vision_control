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
find_package(visualization_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rmcs_executor REQUIRED)
find_package(rmcs_msgs REQUIRED)
find_package(rmcs_description REQUIRED)
find_package(fast_tf REQUIRED)

add_library(
    rmcs_camera_preview_component
    SHARED
    src/camera_preview.cpp
    src/tag_aim.cpp
    src/tag_fire_controller.cpp
)
target_include_directories(
    rmcs_camera_preview_component
    PRIVATE
    ${rmcs_executor_INCLUDE_DIRS}
    ${rmcs_msgs_INCLUDE_DIRS}
    ${rmcs_description_INCLUDE_DIRS}
    ${fast_tf_INCLUDE_DIRS}
    ${rclcpp_INCLUDE_DIRS}
    ${sensor_msgs_INCLUDE_DIRS}
    ${visualization_msgs_INCLUDE_DIRS}
    ${pluginlib_INCLUDE_DIRS}
)
target_link_libraries(
    rmcs_camera_preview_component
    rclcpp::rclcpp
    ${sensor_msgs_LIBRARIES}
    ${visualization_msgs_LIBRARIES}
    ${pluginlib_LIBRARIES}
    ${rmcs_executor_LIBRARIES}
    ${rmcs_description_LIBRARIES}
)

install(
    TARGETS
    rmcs_camera_preview_component
    DESTINATION
    lib/
)

# 脚本安装到 share：rmcs.launch.py 在 tag-test 配置下会自动拉起
# scripts/tag_impact_stats.py（复写纸均值/方差实时统计），部署机同步 install 后同样可用。
install(
    DIRECTORY
    scripts
    DESTINATION
    share/${PROJECT_NAME}
)

## plugins for rmcs_executor
pluginlib_export_plugin_description_file(
    rmcs_executor plugins.xml
)

ament_export_dependencies(rclcpp sensor_msgs visualization_msgs pluginlib rmcs_executor rmcs_msgs rmcs_description fast_tf)
ament_package()
