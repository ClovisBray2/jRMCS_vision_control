"""闭环时间检测公共部分：订阅图像话题并按时间戳统计时间轴。

只关心「图像有没有到、到得稳不稳、延迟多少」，不做任何识别。
"""

import argparse
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image


def add_timeline_args(parser):
    parser.add_argument(
        "--topic", default="/camera/image_raw", help="要检测的图像话题（相机输出）"
    )
    parser.add_argument("--duration", type=float, default=8.0, help="收齐首帧后测多少秒")
    parser.add_argument(
        "--timeout",
        type=float,
        default=5.0,
        help="等待首帧的超时（秒）；超时直接报错退出（相机未连接/未出图）",
    )
    parser.add_argument("--min-fps", type=float, default=10.0, help="实测帧率下限（Hz）")
    parser.add_argument(
        "--max-gap-ms", type=float, default=500.0, help="最大帧间隔上限（毫秒）"
    )
    parser.add_argument(
        "--max-latency-ms",
        type=float,
        default=100.0,
        help="端到端延迟上限（毫秒；接收时刻 − header.stamp）",
    )
    return parser


class ImageTimeline(Node):
    """订阅图像话题，记录每帧的（接收墙上时刻, 帧时间戳）。"""

    def __init__(self, topic, node_name="closed_loop_image"):
        super().__init__(node_name)
        self.received = []  # [(arrival_wall_time, header_stamp_sec)]
        self.topic = topic
        # 相机 camera_preview 用 reliable 发布；best_effort 订阅对两者都兼容
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.sub = self.create_subscription(Image, topic, self.on_image, qos)
        self.get_logger().info(f"订阅 {topic}")

    def on_image(self, msg):
        now = time.time()  # 墙上时钟：和默认 ROS 时间（墙钟）的 header.stamp 可直接相减
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if not self.received:
            self.first_arrival = now
        self.received.append((now, stamp))

    def wait_first(self, timeout):
        """等首帧；等不到返回 False。"""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
            if self.received:
                return True
        return False

    def spin_for(self, duration):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)

    def stats(self):
        """返回时间轴统计 dict（没有帧时返回 None）。"""
        if not self.received:
            return None
        stamps = np.array([s for _, s in self.received])
        arrivals = np.array([t for t, _ in self.received])
        n = len(stamps)
        span = arrivals[-1] - arrivals[0]
        intervals = np.diff(stamps) if n > 1 else np.array([0.0])
        arrival_intervals = np.diff(arrivals) if n > 1 else np.array([0.0])
        latency_ms = (arrivals - stamps) * 1e3
        return {
            "count": n,
            "span": span,
            "fps": (n - 1) / span if span > 0 else 0.0,
            "intervals": intervals,
            "arrival_intervals": arrival_intervals,
            "max_gap_ms": float(intervals.max() * 1e3),
            "jitter_ms": float(intervals.std() * 1e3),
            "latency_ms": latency_ms,
            "out_of_order": int(np.count_nonzero(np.diff(stamps) < -1e-9)),
        }


def print_timeline_report(title, stats, args):
    """打印时间轴报告并返回是否全部通过。"""
    n = stats["count"]
    ok = True
    print()
    print("=" * 60)
    print(title)
    print(
        f"收到 {n} 帧，时间跨度 {stats['span']:.2f}s，实际帧率 {stats['fps']:.1f} Hz"
    )
    print(
        f"帧间隔（header 时间戳）: mean={stats['intervals'].mean() * 1e3:7.2f} ms  "
        f"max={stats['intervals'].max() * 1e3:7.2f} ms  jitter(std)={stats['jitter_ms']:.2f} ms"
    )
    print(
        f"帧间隔（接收到达）    : mean={stats['arrival_intervals'].mean() * 1e3:7.2f} ms  "
        f"max={stats['arrival_intervals'].max() * 1e3:7.2f} ms"
    )
    print(
        f"最大帧间隔: {stats['max_gap_ms']:.1f} ms  （> {args.max_gap_ms:.0f} ms 视为断流/丢帧）"
    )
    print(
        f"端到端延迟 = 接收时刻 - header.stamp: mean={stats['latency_ms'].mean():7.2f} ms  "
        f"max={stats['latency_ms'].max():7.2f} ms  （阈值 {args.max_latency_ms:.0f} ms）"
    )
    print(f"时间戳乱序帧数: {stats['out_of_order']}  （应为 0）")

    checks = [
        ("帧率", stats["fps"] >= args.min_fps, f"{stats['fps']:.1f} >= {args.min_fps} Hz"),
        ("最大帧间隔", stats["max_gap_ms"] <= args.max_gap_ms, f"{stats['max_gap_ms']:.1f} <= {args.max_gap_ms:.0f} ms"),
        (
            "端到端延迟",
            stats["latency_ms"].max() <= args.max_latency_ms,
            f"{stats['latency_ms'].max():.2f} <= {args.max_latency_ms:.0f} ms",
        ),
        ("时间戳单调", stats["out_of_order"] == 0, f"乱序 {stats['out_of_order']} 帧"),
    ]
    for name, passed, detail in checks:
        print(f"  [{'PASS' if passed else 'FAIL'}] {name}: {detail}")
        ok = ok and passed
    return ok
