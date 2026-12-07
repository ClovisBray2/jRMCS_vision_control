cmake_minimum_required(VERSION 3.22)
project(tag_aim_test)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_BUILD_TYPE "Release")
add_compile_options(-Wall -Wextra -Wpedantic -O3)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(pluginlib REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rmcs_executor REQUIRED)
find_package(rmcs_description REQUIRED)
find_package(fast_tf REQUIRED)

add_library(
    tag_aim_test_component
    SHARED
    src/mock_tf.cpp
)
target_include_directories(
    tag_aim_test_component
    PRIVATE
    ${rmcs_executor_INCLUDE_DIRS}
    ${rmcs_description_INCLUDE_DIRS}
    ${fast_tf_INCLUDE_DIRS}
    ${rclcpp_INCLUDE_DIRS}
    ${std_msgs_INCLUDE_DIRS}
    ${geometry_msgs_INCLUDE_DIRS}
    ${pluginlib_INCLUDE_DIRS}
)
target_link_libraries(
    tag_aim_test_component
    rclcpp::rclcpp
    ${std_msgs_LIBRARIES}
    ${geometry_msgs_LIBRARIES}
    ${pluginlib_LIBRARIES}
    ${rmcs_executor_LIBRARIES}
    ${rmcs_description_LIBRARIES}
)

install(
    TARGETS
    tag_aim_test_component
    DESTINATION
    lib/
)

# 测试脚本与 executor 配置安装到 share（部署机同步 install 后同样可用）
install(
    DIRECTORY
    scripts
    config
    DESTINATION
    share/${PROJECT_NAME}
)

## plugins for rmcs_executor
pluginlib_export_plugin_description_file(
    rmcs_executor plugins.xml
)

ament_package()
