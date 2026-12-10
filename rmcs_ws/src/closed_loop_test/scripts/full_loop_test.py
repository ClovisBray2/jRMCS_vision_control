#!/usr/bin/env python3
"""full-loop-test：包含硬件的整体闭环时间检测。

在 camera-loop-test（相机时间戳）的基础上，额外要求**硬件在位**：

  1. 相机：图像话题收不到画面 → 报错退出（相机未连接/未出图）；
  2. C 板：按 robot 配置里的 board_serial_* 序列号检查 USB 设备
     （/sys/bus/usb/devices/*/serial），有任一板卡不在位 → 报错退出；
  3. rmcs_executor：节点不在图里（没 launch-rmcs）→ 报错退出；
  4. 然后对相机图像做时间戳闭环检查（帧率 / 帧间隔 / 最大间隔 / 延迟 / 乱序），
     若 tag_detect 在跑（有 /tag_detect/annotated 发布），顺带给出识别链路的
     hop 延迟（相机帧到达 → 标注帧到达）供参考。

用法:
    python3 full_loop_test.py                      # robot 取 $RMCS_ROBOT_TYPE
    python3 full_loop_test.py --robot dual-sentry  # 显式指定配置
    python3 full_loop_test.py --duration 10

退出码：0 = 通过，1 = 失败（含相机/C 板/executor 任一缺失）。
"""

import argparse
import glob
import os
import re
import sys

import rclpy
from rclpy.executors import SingleThreadedExecutor

from common import ImageTimeline, add_timeline_args, print_timeline_report

DEFAULT_TOPIC = "/camera/image_raw"
ANNOTATED_TOPIC = "/tag_detect/annotated"


# ---------------------------------------------------------------------------
# C 板检测：USB 序列号 vs robot 配置里的 board_serial_*
# ---------------------------------------------------------------------------
def read_robot_config(robot):
    """在 install share / 源码目录里找 <robot>.yaml，返回文本或 None。"""
    root = os.environ.get("RMCS_PATH", "/workspaces/RMCS")
    candidates = [
        os.path.join(root, "rmcs_ws/install/share/rmcs_bringup/config", robot + ".yaml"),
        os.path.join(root, "rmcs_ws/src/rmcs_bringup/config", robot + ".yaml"),
    ]
    for path in candidates:
        if os.path.isfile(path):
            with open(path, encoding="utf-8") as file:
                return file.read()
    return None


def expected_board_serials(robot):
    """从 robot 配置里提取 board_serial_* 序列号列表。"""
    text = read_robot_config(robot)
    if text is None:
        return None
    serials = re.findall(r"board_serial_\w+:\s*\"([^\"]+)\"", text)
    # 过滤占位符：TODO 注释里常见的占位值不该被当成真实板卡
    return [serial for serial in serials if serial and "PLACEHOLDER" not in serial]


def detected_usb_serials():
    """当前 USB 设备序列号（/sys 只读即可，无需 root）。"""
    serials = set()
    for path in glob.glob("/sys/bus/usb/devices/*/serial"):
        try:
            with open(path, encoding="utf-8", errors="replace") as file:
                serial = file.read().strip()
        except OSError:
            continue
        if serial:
            serials.add(serial)
    return serials


def check_c_board(robot):
    """返回 (ok, message)。"""
    if not robot:
        return False, "错误: 没有指定 robot 配置（先 set-robot <名字>，或用 --robot 参数）"
    expected = expected_board_serials(robot)
    if expected is None:
        return False, f"错误: 找不到 robot 配置 {robot}.yaml（先 build-rmcs 或检查 set-robot）"
    if not expected:
        return False, (
            f"错误: {robot}.yaml 里没有 board_serial_* 序列号，无法检测 C 板；"
            f"请在配置里填上真实板卡序列号"
        )
    detected = detected_usb_serials()
    missing = [serial for serial in expected if serial not in detected]
    if missing:
        return False, (
            "错误: 未检测到 C 板连接\n"
            f"    期望板卡序列号: {', '.join(expected)}\n"
            f"    当前 USB 序列号: {', '.join(sorted(detected)) if detected else '（无）'}\n"
            "    请检查 C 板 USB 线/供电，或确认配置里的 board_serial_* 是否正确"
        )
    return True, f"C 板在位: {', '.join(expected)}"


# ---------------------------------------------------------------------------
def check_executor(node):
    names = node.get_node_names()
    return any(name.split("/")[-1] == "rmcs_executor" for name in names)


def main():
    parser = argparse.ArgumentParser(
        description="包含硬件的整体闭环时间检测（相机 + C 板 + executor，全部用时间戳检查）",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    add_timeline_args(parser)
    parser.add_argument(
        "--robot",
        default=os.environ.get("RMCS_ROBOT_TYPE", ""),
        help="robot 配置名（默认取环境变量 RMCS_ROBOT_TYPE，即 set-robot 选的那个）",
    )
    parser.add_argument(
        "--annotated-topic",
        default=ANNOTATED_TOPIC,
        help="识别链路 hop 检查用的标注话题（tag_detect 在跑时才有）",
    )
    args = parser.parse_args()

    # 1) 硬件检查（C 板），不依赖 ROS
    board_ok, board_message = check_c_board(args.robot)
    if not board_ok:
        print(board_message)
        return 1

    rclpy.init()
    node = ImageTimeline(args.topic, "full_loop_test")
    hop_node = None
    executor = SingleThreadedExecutor()
    try:
        # 2) executor 检查（等图发现）
        node.spin_for(1.5)
        if not check_executor(node):
            print("错误: rmcs_executor 未运行（请先在另一个终端 launch-rmcs，等车起来再测）")
            return 1

        # 3) 相机检查
        if not node.wait_first(args.timeout):
            print(
                f"错误: {args.timeout:.0f} 秒内没有收到 {args.topic} 的画面"
                f"（相机未连接 / 相机未出图 / 话题名不对）"
            )
            return 1

        # 4) 时间轴检测 + 识别链路 hop（如果 tag_detect 在跑）
        hop_node = ImageTimeline(args.annotated_topic, "full_loop_hop")
        executor.add_node(node)
        executor.add_node(hop_node)
        import time as _time

        deadline = _time.monotonic() + args.duration
        while _time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)

        stats = node.stats()
        ok = print_timeline_report(
            f"整体闭环时间检测（{args.topic}）", stats, args
        )

        print(f"  [PASS] C 板: {board_message}")
        print(f"  [PASS] executor: 已运行")

        hop_stats = hop_node.stats() if hop_node.received else None
        if hop_stats is not None:
            lat = hop_stats["latency_ms"]
            print(
                f"识别链路 hop（{args.annotated_topic}）: {hop_stats['count']} 帧, "
                f"延迟 mean={lat.mean():.2f} ms max={lat.max():.2f} ms"
            )
        else:
            print(f"  识别链路 hop：未检测到 {args.annotated_topic}（tag_detect 未运行，跳过）")

        print("=" * 60)
        print("PASS: 整体闭环时间检测正常" if ok else "FAIL: 整体闭环时间检测异常")
        return 0 if ok else 1
    except KeyboardInterrupt:
        return 1
    finally:
        try:
            executor.shutdown()
            node.destroy_node()
            if hop_node is not None:
                hop_node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
