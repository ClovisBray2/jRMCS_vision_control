#!/usr/bin/env python3
"""camera-loop-test：相机时间戳闭环检测。

只订阅相机图像话题、只看时间戳，不做任何识别：

  * 5 秒（可调）内收不到画面 → 直接报错退出（相机未连接 / 相机未出图 / 话题名不对）；
  * 收到画面后检查：实际帧率、帧间隔抖动、最大帧间隔（断流/丢帧）、
    时间戳是否单调递增（乱序=中间件问题）、端到端延迟（接收时刻 − header.stamp）。

用法:
    python3 camera_loop_test.py                          # 默认 /camera/image_raw
    python3 camera_loop_test.py --duration 10            # 测 10 秒
    python3 camera_loop_test.py --min-fps 5              # USB2 相机帧率低时放宽
    python3 camera_loop_test.py --topic /camera/image_raw --timeout 8

退出码：0 = 通过，1 = 失败（含相机未连接）。
"""

import argparse
import sys

import rclpy

from common import ImageTimeline, add_timeline_args, print_timeline_report


def main():
    parser = argparse.ArgumentParser(
        description="相机时间戳闭环检测：只测「图像发布→接收」的时间轴",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    add_timeline_args(parser)
    args = parser.parse_args()

    rclpy.init()
    node = ImageTimeline(args.topic, "camera_loop_test")
    try:
        if not node.wait_first(args.timeout):
            print(
                f"错误: {args.timeout:.0f} 秒内没有收到 {args.topic} 的画面"
                f"（相机未连接 / 相机未出图 / 话题名不对）"
            )
            return 1
        node.spin_for(args.duration)
        stats = node.stats()
        ok = print_timeline_report(
            f"相机时间戳闭环检测（{args.topic}）", stats, args
        )
        print("=" * 60)
        print("PASS: 相机时间戳闭环正常" if ok else "FAIL: 相机时间戳闭环异常")
        return 0 if ok else 1
    except KeyboardInterrupt:
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
