from typing import List, Optional
import os

from launch import (
    LaunchContext,
    LaunchDescription,
    LaunchDescriptionEntity,
)
from launch.actions import ExecuteProcess, LogInfo
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _find_impact_script(context: "LaunchContext") -> Optional[str]:
    """找到复写纸统计脚本 tag_impact_stats.py 的路径。

    优先用安装目录（share/rmcs_camera_preview/scripts/，部署机同步 install 后也有），
    找不到再退回源码目录（开发机 RMCS_PATH/rmcs_ws/src/...）。
    """
    candidates = [
        os.path.join(
            FindPackageShare("rmcs_camera_preview").perform(context),
            "scripts",
            "tag_impact_stats.py",
        ),
        os.path.join(
            os.environ.get("RMCS_PATH", "/workspaces/RMCS"),
            "rmcs_ws",
            "src",
            "rmcs_camera_preview",
            "scripts",
            "tag_impact_stats.py",
        ),
    ]
    for candidate in candidates:
        if os.path.isfile(candidate):
            return candidate
    return None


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

        entities.append(
            LogInfo(
                msg=f"Starting RMCS on robot '{robot_config}'{'(automatic)' if is_automatic else ''} -> {robot_name}.yaml"
            )
        )

        robot_yaml=os.path.join(
            FindPackageShare("rmcs_bringup").perform(context), #找到已安装的bringup包
            "config",
            robot_name + ".yaml",   
        )
        entities.append(
            Node(
                package="rmcs_executor",  #指定执行器所在的包
                executable="rmcs_executor", # 读取硬件、云台和跟踪组件配置
                parameters=[robot_yaml],  # 读取硬件、云台和跟踪组件配置   
                respawn=True,  #执行器退出后由launch重启
                respawn_delay=1.0, #等待1秒后重启
                output="log",  # 日志输出到log文件
            )
        )

        if robot_name == "mini-infantry":
            tag_detect_script = os.path.join(
                FindPackageShare("rmcs_camera_preview").perform(context),#找到已安装的相机预览包
                "scripts", # 进入已安装的脚本目录
                "tag_detect.py", # 选用现有的 ArUco 识别脚本
            )
            entities.append(        #把识别进程加入同一次启动
                ExecuteProcess(
                    cmd=[
                        "python3","-X","faulthandler",tag_detect_script,
                        "--ros-args","--params-file",robot_yaml],
                    output="screen", #在终端显示识别日志
                )
            )

        # 标签测试配置（tag-test / *-tag-test）是相机/标签调试专用配置：额外拉起「复写纸点迹均值/方差实时统计」节点
        # （等价于 tag-var-live：强制点迹模式，画面里不识别 ArUco 标签；有点迹→发布纸面俯视图并标出点+1σ 椭圆，
        # 没有点迹→显示相机原画面），终端会滚动打印 hits / mean / std / var / 1σ 椭圆，并发布
        #   /tag_impact/annotated、/tag_impact/annotated/compressed、/tag_impact/stats
        # 供 Foxglove 查看。用环境变量控制：
        #   TAG_IMPACT_MARKER（标签黑边尺寸，米，默认 0.12）
        #   TAG_IMPACT_TOPIC（统计用图像话题，默认 /camera/image_raw）
        #   TAG_IMPACT_PRINT_EVERY（每 N 帧打印一次，默认 30）
        #   TAG_TEST_DISABLE_IMPACT=1（关闭这个自动统计节点）
        # 所有「标签测试」配置（tag-test、dual-sentry-tag-test、dual-infantry-tag-test）都自动附带统计节点
        if (robot_name == "tag-test" or robot_name.endswith("-tag-test")) and os.environ.get(
            "TAG_TEST_DISABLE_IMPACT", ""
        ) != "1":
            impact_script = _find_impact_script(context)
            if impact_script is None:
                entities.append(
                    LogInfo(
                        msg="tag-test: 未找到 tag_impact_stats.py，跳过复写纸统计节点"
                    )
                )
            else:
                marker_size = os.environ.get("TAG_IMPACT_MARKER", "0.12")
                image_topic = os.environ.get("TAG_IMPACT_TOPIC", "/camera/image_raw")
                print_every = os.environ.get("TAG_IMPACT_PRINT_EVERY", "30")
                entities.append(
                    LogInfo(
                        msg=f"tag-test: 同时启动复写纸点迹均值/方差实时统计（不识别标签）"
                        f"({image_topic}, marker_size={marker_size} m)"
                    )
                )
                entities.append(
                    ExecuteProcess(
                        cmd=[
                            "python3",
                            "-X",
                            "faulthandler",
                            impact_script,
                            "--topic",
                            image_topic,
                            "--marker-size",
                            marker_size,
                            "--print-every",
                            print_every,
                            "--dots-only",
                        ],
                        output="screen",
                    )
                )

        if is_automatic:
            pass

        return entities


def generate_launch_description():
    ld = LaunchDescription([MyLaunchDescriptionEntity()])

    return ld
