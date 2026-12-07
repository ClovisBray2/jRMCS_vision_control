#!/usr/bin/env python3
"""标签瞄准闭环测试：合成相机。

不需要真实相机：把 ArUco 标签按给定 3D 位姿渲染到 1440x1080 的画面上，
发布 sensor_msgs/Image（默认 /tag_aim_test/image），同时把该帧的精确位姿
（ground truth）以 JSON 发到 /tag_aim_test/ground_truth，供校验脚本比对。

用法示例：
    python3 mock_camera.py                          # 静态：正前方 2m，id=0，0.12m 标签
    python3 mock_camera.py --distance 1.5 --x 0.2   # 偏右 0.2m
    python3 mock_camera.py --pattern lissajous      # 左右/上下扫动
    python3 mock_camera.py --motion-yaw 5          # 不动，只做 ±5° 旋转

标签位姿约定（与 tag_detect.py 一致，相机光学系）：
    x 向右、y 向下、z 向前；tvec = 标签中心位置；
    标签面朝相机（tag 的 +z 指向相机，即相机 -z 方向）。
"""

import argparse
import json
import math
import sys

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String

# 与 tag_detect.py 默认内参/畸变完全一致（1440x1080 标定值）
CAMERA_MATRIX = [
    1.722231837421459e03,
    0.0,
    7.013056440882832e02,
    0.0,
    1.724876404292754e03,
    5.645821718351237e02,
    0.0,
    0.0,
    1.0,
]
DISTORT_COEFF = [-0.064232403853946, -0.087667493884102, 0.0, 0.0, 0.792381808294582]

DICTIONARIES = {
    "DICT_4X4_50": cv2.aruco.DICT_4X4_50,
    "DICT_4X4_100": cv2.aruco.DICT_4X4_100,
    "DICT_5X5_50": cv2.aruco.DICT_5X5_50,
    "DICT_6X6_50": cv2.aruco.DICT_6X6_50,
}


def make_dictionary(name):
    """新旧 OpenCV 兼容的字典构造（同 tag_detect.py）。"""
    if hasattr(cv2.aruco, "Dictionary_get"):
        return cv2.aruco.Dictionary_get(DICTIONARIES[name])
    return cv2.aruco.getPredefinedDictionary(DICTIONARIES[name])


def marker_bitmap(dictionary, tag_id, side_px):
    """新旧 OpenCV 兼容的标签位图（同 tag_detect.py 的思路）。"""
    if hasattr(cv2.aruco, "drawMarker"):
        return cv2.aruco.drawMarker(dictionary, tag_id, side_px)
    return cv2.aruco.generateImageMarker(dictionary, tag_id, side_px)


class MockCamera(Node):
    def __init__(self, args):
        super().__init__("tag_aim_test_camera")
        self.args = args
        self.dictionary = make_dictionary(args.dictionary)
        self.K = np.array(args.camera_matrix, dtype=np.float64).reshape(3, 3)
        self.D = np.array(args.distort_coeff, dtype=np.float64)
        self.width = args.width
        self.height = args.height
        # 内参按「标定分辨率 1440x1080 -> 渲染分辨率」等比缩放（与 tag_detect 的缩放逻辑一致），
        # 否则 720x540 画布上用 1440x1080 的内参投影，标签会跑到画面外。
        sx = self.width / 1440.0
        sy = self.height / 1080.0
        self.K_render = self.K.copy()
        self.K_render[0, 0] *= sx  # fx
        self.K_render[0, 2] *= sx  # cx
        self.K_render[1, 1] *= sy  # fy
        self.K_render[1, 2] *= sy  # cy
        self.marker_side = 400
        self.marker = self._render_marker_bitmap(args.tag_id)

        # 用 RELIABLE（与 camera_preview 一致）：BEST_EFFORT 下大图像在本机 DDS 上丢帧严重，
        # 720x540 会掉到 ~4Hz，RELIABLE 才能稳定 10Hz。tag_detect 用 BEST_EFFORT 订阅，两者兼容。
        reliable = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.image_pub = self.create_publisher(Image, args.image_topic, reliable)
        self.gt_pub = self.create_publisher(String, args.ground_truth_topic, 1)
        self.timer = self.create_timer(1.0 / args.fps, self.tick)
        self.t0 = self.get_clock().now().nanoseconds * 1e-9

        # 标签本体坐标系：x 右、y 下、z 朝相机（与 tag_detect 的 PnP 目标点一致）
        self.half = args.marker_size / 2.0
        self.object_points = np.array(
            [
                [-self.half, +self.half, 0.0],
                [+self.half, +self.half, 0.0],
                [+self.half, -self.half, 0.0],
                [-self.half, -self.half, 0.0],
            ],
            dtype=np.float32,
        )
        # 标签面朝相机：R = diag(1,-1,-1)（marker +z 指向相机方向）
        self.base_rotation = np.diag([1.0, -1.0, -1.0])

        self.get_logger().info(
            f"合成相机: {args.image_topic} {self.width}x{self.height} @ {args.fps}fps, "
            f"tag id={args.tag_id} size={args.marker_size}m, "
            f"distance={args.distance}m x={args.x} y={args.y} pattern={args.pattern}"
        )

    def _render_marker_bitmap(self, tag_id):
        side = self.marker_side
        bitmap = marker_bitmap(self.dictionary, tag_id, side)
        if bitmap is None:
            raise SystemExit(f"drawMarker 失败: tag_id={tag_id} 不在字典里")
        return bitmap

    def _pose_at(self, elapsed):
        """返回当前帧标签中心的 tvec（光学系，米）。"""
        a = self.args
        x, y, z = a.x, a.y, a.distance
        if a.pattern == "lissajous":
            x += a.amplitude_x * math.sin(2.0 * math.pi * a.frequency * elapsed)
            y += a.amplitude_y * math.cos(2.0 * math.pi * a.frequency * 0.7 * elapsed)
            z += a.amplitude_z * math.sin(2.0 * math.pi * a.frequency * 0.55 * elapsed)
        elif a.pattern == "circle":
            x += a.amplitude_x * math.cos(2.0 * math.pi * a.frequency * elapsed)
            y += a.amplitude_y * math.sin(2.0 * math.pi * a.frequency * elapsed)
        return np.array([x, y, z], dtype=np.float64)

    def _rotation(self, elapsed):
        a = self.args
        yaw = math.radians(a.yaw_deg)
        pitch = math.radians(a.pitch_deg)
        roll = math.radians(a.roll_deg)
        yaw += math.radians(a.motion_yaw) * math.sin(2.0 * math.pi * a.frequency * elapsed)
        pitch += math.radians(a.motion_pitch) * math.cos(
            2.0 * math.pi * a.frequency * 0.7 * elapsed
        )
        ry = np.array(
            [
                [math.cos(yaw), 0.0, math.sin(yaw)],
                [0.0, 1.0, 0.0],
                [-math.sin(yaw), 0.0, math.cos(yaw)],
            ]
        )
        rx = np.array(
            [
                [1.0, 0.0, 0.0],
                [0.0, math.cos(pitch), -math.sin(pitch)],
                [0.0, math.sin(pitch), math.cos(pitch)],
            ]
        )
        rz = np.array(
            [
                [math.cos(roll), -math.sin(roll), 0.0],
                [math.sin(roll), math.cos(roll), 0.0],
                [0.0, 0.0, 1.0],
            ]
        )
        return self.base_rotation @ ry @ rx @ rz

    def _render_frame(self, elapsed):
        a = self.args
        img = np.full((self.height, self.width, 3), 70, np.uint8)
        # 白色桌面/靶纸区域，给检测一点“纸面”背景（不影响标签本身）
        cv2.rectangle(
            img,
            (self.width // 8, self.height // 8),
            (self.width * 7 // 8, self.height * 7 // 8),
            (255, 255, 255),
            -1,
        )

        tvec = self._pose_at(elapsed)
        rotation = self._rotation(elapsed)
        rvec = cv2.Rodrigues(rotation)[0]

        image_points, _ = cv2.projectPoints(
            self.object_points, rvec, tvec, self.K_render, self.D
        )
        quad = np.asarray(image_points, dtype=np.float32).reshape(4, 2)
        side = float(self.marker_side)
        src = np.array(
            [[0.0, 0.0], [side, 0.0], [side, side], [0.0, side]], dtype=np.float32
        )
        homography = cv2.getPerspectiveTransform(src, quad)
        warped = cv2.warpPerspective(self.marker, homography, (self.width, self.height))
        # 标签区域先刷黑（黑色格），再把标签位图里的白色格贴成白色——
        # 直接按 warped>0 覆盖会把“黑色格”当背景漏出来，图案就错了。
        cv2.fillConvexPoly(img, np.round(quad).astype(np.int32), (0, 0, 0))
        img[warped > 0] = 255

        return img, tvec, rotation

    def tick(self):
        elapsed = self.get_clock().now().nanoseconds * 1e-9 - self.t0
        img, tvec, rotation = self._render_frame(elapsed)

        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "camera"
        msg.height = self.height
        msg.width = self.width
        msg.encoding = "bgr8"
        msg.is_bigendian = 0
        msg.step = self.width * 3
        msg.data = img.tobytes()
        self.image_pub.publish(msg)

        stamp = msg.header.stamp
        ground_truth = {
            "stamp": elapsed,
            "ros_stamp_ns": int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec),
            "id": self.args.tag_id,
            "marker_size": self.args.marker_size,
            "tvec": [float(tvec[0]), float(tvec[1]), float(tvec[2])],
            "distance": float(np.linalg.norm(tvec)),
            "rotation": [[float(v) for v in row] for row in rotation],
            "camera_translation": [float(v) for v in self.args.camera_translation],
            "muzzle_translation": [float(v) for v in self.args.muzzle_translation],
        }
        self.gt_pub.publish(String(data=json.dumps(ground_truth, ensure_ascii=False)))


def build_arg_parser():
    parser = argparse.ArgumentParser(
        description="标签瞄准闭环测试：合成相机（ArUco 标签按给定位姿渲染）",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--image-topic", default="/tag_aim_test/image")
    parser.add_argument("--ground-truth-topic", default="/tag_aim_test/ground_truth")
    parser.add_argument("--tag-id", type=int, default=0)
    parser.add_argument("--marker-size", type=float, default=0.12, help="标签黑边边长（米）")
    parser.add_argument("--dictionary", default="DICT_4X4_50")
    parser.add_argument("--width", type=int, default=720)
    parser.add_argument("--height", type=int, default=540)
    parser.add_argument("--fps", type=float, default=10.0)
    parser.add_argument(
        "--distance", type=float, default=2.0, help="标签中心沿相机光轴的距离（米）"
    )
    parser.add_argument("--x", type=float, default=0.0, help="标签横向偏移（米，向右为正）")
    parser.add_argument("--y", type=float, default=0.0, help="标签纵向偏移（米，向下为正）")
    parser.add_argument(
        "--pattern",
        default="static",
        choices=("static", "lissajous", "circle"),
        help="运动模式（lissajous/circle 会附加到 x/y/z 上）",
    )
    parser.add_argument("--amplitude-x", type=float, default=0.3)
    parser.add_argument("--amplitude-y", type=float, default=0.2)
    parser.add_argument("--amplitude-z", type=float, default=0.2)
    parser.add_argument("--frequency", type=float, default=0.3, help="运动频率（Hz）")
    parser.add_argument("--yaw-deg", type=float, default=0.0, help="标签基础偏航（度）")
    parser.add_argument("--pitch-deg", type=float, default=0.0, help="标签基础俯仰（度）")
    parser.add_argument("--roll-deg", type=float, default=0.0, help="标签基础滚转（度）")
    parser.add_argument(
        "--motion-yaw",
        type=float,
        default=0.0,
        help="运动时附加的偏航幅度（度；lissajous 用 sin/cos）",
    )
    parser.add_argument(
        "--motion-pitch",
        type=float,
        default=0.0,
        help="运动时附加的俯仰幅度（度）",
    )
    parser.add_argument(
        "--camera-translation",
        type=float,
        nargs=3,
        default=[0.084, 0.0, 0.048],
        help="相机在 pitch 系的安装位置（米），只写进 ground truth，供校验脚本算期望方向",
    )
    parser.add_argument(
        "--muzzle-translation",
        type=float,
        nargs=3,
        default=[0.0, 0.0, 0.0],
        help="枪口在 pitch 系的安装位置（米），同上",
    )
    return parser


def main():
    parser = build_arg_parser()
    args = parser.parse_args()
    if args.dictionary not in DICTIONARIES:
        parser.error(f"不支持的字典 {args.dictionary}，可选：{list(DICTIONARIES)}")
    args.camera_matrix = CAMERA_MATRIX
    args.distort_coeff = DISTORT_COEFF

    rclpy.init()
    node = MockCamera(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
