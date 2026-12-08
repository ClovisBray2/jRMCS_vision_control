from typing import List, Optional
import os

from launch import (
    LaunchContext,
    LaunchDescription,
    LaunchDescriptionEntity,
)
from launch.actions import LogInfo
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


class MyLaunchDescriptionEntity(LaunchDescriptionEntity):
    def visit(
        self, context: "LaunchContext"
    ) -> Optional[List["LaunchDescriptionEntity"]]:
        entities = []

        robot_config = LaunchConfiguration("robot").perform(context)
        if robot_config.startswith("auto."):
            is_automatic = True
            robot_name = robot_config[5:]
        else:
            is_automatic = False
            robot_name = robot_config

        if robot_name == "mini_infantry1-tag-test":
            robot_name = "mini_infantry1"

        entities.append(
            LogInfo(
                msg=f"Starting RMCS on robot '{robot_config}'{'(automatic)' if is_automatic else ''} -> {robot_name}.yaml"
            )
        )

        config_dir = os.path.join(FindPackageShare("rmcs_bringup").perform(context), "config")
        config = os.path.join(config_dir, robot_name + ".yaml")
        executor_parameters = [config]
        detector_parameters = [config]
        if robot_name == "tag-distance-bench":
            detector_parameters.insert(0, os.path.join(config_dir, "tag-distance-test.yaml"))
        if robot_name in ("tag-distance-test", "tag-distance-bench"):
            executor_parameters = [os.path.join(config_dir, "tag-test.yaml"), *detector_parameters]
        if robot_name in ("mini_infantry1", "tag-distance-test", "tag-distance-bench"):
            entities.append(
                Node(
                    package="rmcs_camera_preview",
                    executable="tag_detect.py",
                    parameters=detector_parameters,
                    output="screen",
                )
            )

        entities.append(
            Node(
                package="rmcs_executor",
                executable="rmcs_executor",
                parameters=executor_parameters,
                respawn=True,
                respawn_delay=1.0,
                output="log",  # stdout and stderr are logged to launch log file and stderr to the screen.
            )
        )

        if is_automatic:
            pass

        return entities


def generate_launch_description():
    ld = LaunchDescription([MyLaunchDescriptionEntity()])

    return ld
