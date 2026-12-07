#!/usr/bin/env python3
"""相机时间戳闭环测试（只测「图像发布→接收」的时间轴，不做任何识别）。

两种模式：

1) 自闭环（默认，不需要相机）：
   本进程既发布会合成帧（header.stamp = 发布时刻），又订阅回来，检查：
     收到帧数 / 实际帧率、帧间隔抖动、最大间隔（丢帧）、时间戳是否单调递增、
     端到端延迟（接收时刻 - header.stamp）= 序列化 + DDS 传输 + 回调调度。

2) 相机闭环（--camera）：
   只订阅真实相机话题，等第一帧；**超时收不到就直接报错退出**（相机没连接/没出图）：
     "错误: N 秒内没有收到 <topic> 的画面（相机未连接 / 相机未出图 / 话题名不对）"
   收到后检查：帧率、帧间隔、最大间隔、时间戳单调性、header 延迟。

退出码：0 = 通过，1 = 失败（含相机未连接）。
"""

import argparse
import math
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image


class CamLoopTest(Node):
    def __init__(self, args):
        super().__init__("cam_loop_test")
        self.args = args
        self.received = []  # [(arrival_wall, header_sec)]
        self.first_arrival = None
        self.last_arrival = None
        self.pub = None
        self.pub_count = 0
        self.publish_times = []

        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        if args.camera_topic:
            self.sub = self.create_subscription(
                Image, args.camera_topic, self.on_image, reliable
            )
            self.get_logger().info(
                f"相机闭环：订阅 {args.camera_topic}（等待首帧，超时 {args.camera_timeout:.0f}s）"
            )
        else:
            self.pub = self.create_publisher(Image, args.topic, reliable)
            self.sub = self.create_subscription(Image, args.topic, self.on_image, reliable)
            self.timer = self.create_timer(max(1.0 / args.fps, 0.001), self.publish_frame)
            self.get_logger().info(
                f"自闭环：{args.topic}（{args.width}x{args.height} @ {args.fps:.0f}fps，"
                f"运行 {args.duration:.0f}s）"
            )

    # ------------------------------------------------------------------ 发布
    def publish_frame(self):
        now = self.get_clock().now()
        msg = Image()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = "cam_loop"
        msg.height = self.args.height
        msg.width = self.args.width
        msg.encoding = "mono8"
        msg.is_bigendian = 0
        msg.step = self.args.width
        msg.data = bytes(self.args.width * self.args.height)
        self.pub.publish(msg)
        self.pub_count += 1
        self.publish_times.append(now.nanoseconds * 1e-9)

    # ------------------------------------------------------------------ 接收
    def on_image(self, msg):
        # 用墙上时钟接收时刻（默认 ROS 时间=墙钟），才能和 header.stamp 直接相减
        now = time.time()
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.first_arrival is None:
            self.first_arrival = now
        self.last_arrival = now
        self.received.append((now, stamp))

    # ------------------------------------------------------------------ 统计
    def summarize(self):
        a = self.args
        n = len(self.received)
        ok = True
        print()
        print("=" * 56)
        print(f"相机时间戳闭环测试（{'相机模式 ' + a.camera_topic if a.camera_topic else '自闭环' }）")

        if n == 0:
            if a.camera_topic:
                print(
                    f"错误: {a.camera_timeout:.0f} 秒内没有收到 {a.camera_topic} 的画面"
                    f"（相机未连接 / 相机未出图 / 话题名不对）"
                )
            else:
                print("错误: 自闭环没有收到任何帧（发布端/订阅端话题不一致？）")
            print("=" * 56)
            return 1

        stamps = np.array([s for _, s in self.received])
        arrivals = np.array([t for t, _ in self.received])
        intervals = np.diff(stamps) if n > 1 else np.array([0.0])
        arrival_intervals = np.diff(arrivals) if n > 1 else np.array([0.0])
        span = arrivals[-1] - arrivals[0]
        fps = (n - 1) / span if span > 0 else 0.0
        # 端到端延迟 = 接收墙上时刻 - header.stamp（要求同一时钟域；默认 ROS 时间下成立）
        latency_ms = (arrivals - stamps) * 1e3
        out_of_order = int(np.count_nonzero(np.diff(stamps) < -1e-9))

        print(f"收到 {n} 帧 / 发布 {self.pub_count} 帧，时间跨度 {span:.2f}s，实际帧率 {fps:.1f} Hz")
        print(f"帧间隔（header 时间戳）: mean={intervals.mean() * 1e3:7.2f} ms  "
              f"max={intervals.max() * 1e3:7.2f} ms  jitter(std)={intervals.std() * 1e3:6.2f} ms")
        print(f"帧间隔（接收到达）  : mean={arrival_intervals.mean() * 1e3:7.2f} ms  "
              f"max={arrival_intervals.max() * 1e3:7.2f} ms")
        print(f"最大帧间隔: {intervals.max() * 1e3:.1f} ms  （> {a.max_gap_ms:.0f} ms 视为断流/丢帧）")
        print(f"端到端延迟 = 接收时刻 - header.stamp: mean={latency_ms.mean():7.2f} ms  "
              f"max={latency_ms.max():7.2f} ms  （阈值 {a.max_latency_ms:.0f} ms）")
        print(f"时间戳乱序帧数: {out_of_order}  （应为 0）")

        checks = [
            ("帧率", fps >= a.min_fps, f"{fps:.1f} >= {a.min_fps} Hz"),
            ("最大帧间隔", intervals.max() * 1e3 <= a.max_gap_ms,
             f"{intervals.max() * 1e3:.1f} <= {a.max_gap_ms:.0f} ms"),
            ("端到端延迟", latency_ms.max() <= a.max_latency_ms,
             f"{latency_ms.max():.2f} <= {a.max_latency_ms:.0f} ms"),
            ("时间戳单调", out_of_order == 0, f"乱序 {out_of_order} 帧"),
        ]
        for name, passed, detail in checks:
            print(f"  [{'PASS' if passed else 'FAIL'}] {name}: {detail}")
            ok = ok and passed

        print("=" * 56)
        print("PASS: 相机时间戳闭环正常" if ok else "FAIL: 相机时间戳闭环异常")
        return 0 if ok else 1


def build_arg_parser():
    parser = argparse.ArgumentParser(
        description="相机时间戳闭环测试（只测图像发布/接收时间轴，不识别任何目标）",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--topic", default="/tag_aim_test/cam_loop", help="自闭环话题")
    parser.add_argument(
        "--camera",
        dest="camera_topic",
        default="",
        help="相机闭环用话题（如 /camera/image_raw）；给了就只订阅，不发布",
    )
    parser.add_argument("--width", type=int, default=320, help="自闭环合成帧宽")
    parser.add_argument("--height", type=int, default=240, help="自闭环合成帧高")
    parser.add_argument("--fps", type=float, default=20.0, help="自闭环发布帧率")
    parser.add_argument("--duration", type=float, default=8.0, help="自闭环运行时长（秒）")
    parser.add_argument(
        "--min-fps", type=float, default=10.0, help="实测帧率下限（Hz）"
    )
    parser.add_argument(
        "--max-gap-ms", type=float, default=500.0, help="最大帧间隔上限（毫秒）"
    )
    parser.add_argument(
        "--max-latency-ms",
        type=float,
        default=100.0,
        help="端到端延迟上限（毫秒；接收时刻 − header.stamp）",
    )
    parser.add_argument(
        "--camera-timeout",
        type=float,
        default=5.0,
        help="相机模式等待首帧的超时（秒），超时直接报错退出",
    )
    return parser


def main():
    parser = build_arg_parser()
    args = parser.parse_args()

    rclpy.init()
    node = CamLoopTest(args)
    deadline = time.monotonic() + (args.duration if not args.camera_topic else args.camera_timeout)

    try:
        if args.camera_topic:
            # 相机模式：先等首帧，等不到就交给 summarize 报错（相机未连接/未出图）
            first_deadline = time.monotonic() + args.camera_timeout
            while time.monotonic() < first_deadline and not node.received:
                rclpy.spin_once(node, timeout_sec=0.02)
            if node.received:
                # 收到首帧后测满 duration
                deadline = time.monotonic() + args.duration
                while time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.02)
        else:
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.02)
    except KeyboardInterrupt:
        pass
    finally:
        result = node.summarize()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return result


if __name__ == "__main__":
    sys.exit(main())
