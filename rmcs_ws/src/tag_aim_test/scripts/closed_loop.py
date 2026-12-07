#!/usr/bin/env python3
"""标签瞄准闭环测试：校验脚本。

对合成相机（mock_camera.py）渲染出的每一帧，拿 tag_detect 的识别结果和
rmcs::TagAimComponent 的瞄准方向，与 ground truth 逐帧比对：

  1. 标签位置误差  ||p_det - p_gt||（相机光学系，mm）
  2. 距离误差      |d_det - d_gt|，含绝对误差与相对误差（%）
  3. 瞄准方向误差  实际 /tag_aim/control_direction 与期望方向的夹角（度）

期望方向与 TagAimComponent 的算法一致（tag_aim.cpp）：
  p_camera_link = M_optical_to_camera_link * p_optical      # 光学系 -> 云台相机系
  p_target_odom = p_camera_link + camera_translation         # 静态 TF（odom == pitch）
  p_muzzle_odom = muzzle_translation
  expected_dir  = normalize(p_target_odom - p_muzzle_odom)   # odom_imu 下枪口指向标签

退出码：0 = 通过，1 = 失败（没收到数据 / 误差超阈值）。
"""

import argparse
import math
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from visualization_msgs.msg import MarkerArray

# 与 tag_aim.cpp 中的常量一致：光学系(x右,y下,z前) -> camera_link(x前,y左,z上)
M_OPTICAL_TO_CAMERA_LINK = np.array(
    [
        [0.0, 0.0, 1.0],
        [-1.0, 0.0, 0.0],
        [0.0, -1.0, 0.0],
    ]
)


def normalize(v):
    n = float(np.linalg.norm(v))
    if n < 1e-9:
        return None
    return v / n


def expected_direction(ground_truth):
    """按 TagAimComponent 的算法算出期望的瞄准方向（odom_imu 系）。"""
    p_optical = np.array(ground_truth["tvec"], dtype=np.float64)
    camera_translation = np.array(ground_truth["camera_translation"], dtype=np.float64)
    muzzle_translation = np.array(ground_truth["muzzle_translation"], dtype=np.float64)
    p_camera_link = M_OPTICAL_TO_CAMERA_LINK @ p_optical
    p_target_odom = p_camera_link + camera_translation
    return normalize(p_target_odom - muzzle_translation)


class ClosedLoopChecker(Node):
    def __init__(self, args):
        super().__init__("tag_aim_test_checker")
        self.args = args
        best_effort = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)

        self.ground_truth_by_stamp = {}  # ros_stamp_ns -> ground truth（按图像时间戳配对）
        self.ground_truth_count = 0
        self.marker_count = 0
        self.last_marker_time = 0.0
        self.last_should_control = False
        self.last_direction = None
        self.last_direction_time = 0.0
        self.direction_count = 0

        self.samples = []
        self.pending = None  # (ground_truth, p_det, marker_time)：等方向更新后评估
        self.start_time = time.monotonic()

        self.create_subscription(
            String, args.ground_truth_topic, self.on_ground_truth, 1
        )
        self.create_subscription(
            MarkerArray, args.markers_topic, self.on_markers, 1
        )
        self.create_subscription(
            Bool, args.should_control_topic, self.on_should_control, 1
        )
        from geometry_msgs.msg import Vector3

        self.create_subscription(
            Vector3,
            args.direction_topic,
            self.on_direction,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        # 仅用于保活/日志节流；采样在 on_markers 里按时间戳配对

        self.get_logger().info(
            f"校验中：gt={args.ground_truth_topic}, markers={args.markers_topic}, "
            f"direction={args.direction_topic}（{args.duration:.0f}s）"
        )

    # ------------------------------------------------------------------ 回调
    def on_ground_truth(self, msg):
        import json

        try:
            ground_truth = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        stamp_ns = int(ground_truth.get("ros_stamp_ns", -1))
        if stamp_ns >= 0:
            self.ground_truth_by_stamp[stamp_ns] = ground_truth
            if len(self.ground_truth_by_stamp) > 120:  # 只保留最近约 12 秒
                for old_stamp in list(self.ground_truth_by_stamp)[:60]:
                    self.ground_truth_by_stamp.pop(old_stamp, None)
        self.ground_truth_count += 1

    def on_markers(self, msg):
        now = time.monotonic()
        for marker in msg.markers:
            if marker.ns != "tag":
                continue
            if int(marker.id) != self.args.tag_id and self.args.tag_id >= 0:
                continue
            self.marker_count += 1
            self.last_marker_time = now
            stamp_ns = int(marker.header.stamp.sec) * 1_000_000_000 + int(
                marker.header.stamp.nanosec
            )
            ground_truth = self.ground_truth_by_stamp.get(stamp_ns)
            if ground_truth is None:
                continue
            p_det = np.array(
                [
                    marker.pose.position.x,
                    marker.pose.position.y,
                    marker.pose.position.z,
                ],
                dtype=np.float64,
            )
            # 方向由 TagAimComponent 在本帧 marker 之后才更新，先挂起，
            # 等下一条 control_direction 再评估，避免用上一帧方向配对当前帧位置。
            self.pending = (ground_truth, p_det, now)
            break

    def on_direction(self, msg):
        self.last_direction = np.array([msg.x, msg.y, msg.z], dtype=np.float64)
        self.last_direction_time = time.monotonic()
        self.direction_count += 1
        # 上一条 marker 已挂起时，用「marker 之后至少 20ms 才发出的」方向评估，
        # 确保 direction 母线已经吃到本帧 marker 的结果（避免和上一帧方向配对）。
        if self.pending is not None:
            ground_truth, p_det, marker_time = self.pending
            age = time.monotonic() - marker_time
            if 0.02 <= age <= 1.0:
                self.pending = None
                self.evaluate(ground_truth, p_det)

    def evaluate(self, ground_truth, p_det):
        p_gt = np.array(ground_truth["tvec"], dtype=np.float64)
        d_gt = float(ground_truth["distance"])
        d_det = float(np.linalg.norm(p_det))

        sample = {
            "pos_err_mm": 1000.0 * float(np.linalg.norm(p_det - p_gt)),
            "dist_err_mm": 1000.0 * abs(d_det - d_gt),
            "dist_rel": abs(d_det - d_gt) / max(d_gt, 1e-6),
            "gt": ground_truth,
        }
        exp_dir = expected_direction(ground_truth)
        if exp_dir is not None:
            sample["expected_dir"] = exp_dir.tolist()
            if self.last_direction is not None and self.last_should_control:
                actual = normalize(self.last_direction)
                if actual is not None:
                    cos_angle = float(np.clip(np.dot(actual, exp_dir), -1.0, 1.0))
                    sample["angle_err_deg"] = math.degrees(math.acos(cos_angle))
                    # 诊断用：以「识别到的位置」算期望方向，隔离检测误差，
                    # 只剩 TagAimComponent 的坐标变换/平滑/死区带来的误差。
                    exp_dir_marker = expected_direction(
                        {**ground_truth, "tvec": p_det.tolist()}
                    )
                    if exp_dir_marker is not None:
                        cos2 = float(np.clip(np.dot(actual, exp_dir_marker), -1.0, 1.0))
                        sample["angle_err_marker_deg"] = math.degrees(math.acos(cos2))
        self.samples.append(sample)

    def on_should_control(self, msg):
        self.last_should_control = bool(msg.data)

    # ------------------------------------------------------------------ 采样
    # 采样由 on_markers 按图像时间戳与 ground truth 精确配对完成（见 on_markers）。

    # ------------------------------------------------------------------ 收尾
    def summarize(self):
        a = self.args
        print()
        print("=" * 64)
        print(f"闭环测试样本: {len(self.samples)} 个"
              f"（ground truth {self.ground_truth_count} 帧, 识别 {self.marker_count} 帧,"
              f" 方向 {self.direction_count} 帧）")
        if not self.samples:
            print("FAIL: 没有采到有效样本（检查 mock_camera / tag_detect 是否在看同一话题）")
            return 1

        ok = len(self.samples) >= a.min_samples
        pos_errs = [s["pos_err_mm"] for s in self.samples]
        dist_abs = [s["dist_err_mm"] for s in self.samples]
        dist_rels = [s["dist_rel"] for s in self.samples]
        angles = [s["angle_err_deg"] for s in self.samples if "angle_err_deg" in s]

        print(f"标签位置误差: mean={np.mean(pos_errs):6.2f} mm  max={np.max(pos_errs):6.2f} mm"
              f"  (阈值 {a.max_pos_mm} mm)")
        print(f"距离绝对误差: mean={np.mean(dist_abs):6.2f} mm  max={np.max(dist_abs):6.2f} mm")
        print(f"距离相对误差: mean={np.mean(dist_rels) * 100:6.2f} %   "
              f"max={np.max(dist_rels) * 100:6.2f} %  (阈值 {a.max_dist_rel * 100:.0f}%)")

        if a.no_direction:
            print("瞄准方向：本次跳过校验（--no-direction）")
        elif not angles:
            print("FAIL: 没有收到 瞄准方向/使能 数据——rmcs_executor(TagAimComponent) 没在跑？")
            ok = False
        else:
            print(f"瞄准方向角误差: mean={np.mean(angles):6.3f}° max={np.max(angles):6.3f}°"
                  f"  (阈值 {a.max_angle_deg}°)")
            marker_angles = [
                s["angle_err_marker_deg"]
                for s in self.samples
                if "angle_err_marker_deg" in s
            ]
            if marker_angles:
                print(f"  （诊断）只用识别位置算方向: mean={np.mean(marker_angles):6.4f}° "
                      f"max={np.max(marker_angles):6.4f}°  —— 反映 TagAim 坐标变换误差，"
                      f"上面的残差主要来自识别误差/时间对齐")

        checks = [
            ("样本数", len(self.samples) >= a.min_samples,
             f"{len(self.samples)} >= {a.min_samples}"),
            ("位置误差", np.max(pos_errs) <= a.max_pos_mm,
             f"max {np.max(pos_errs):.2f} <= {a.max_pos_mm}"),
            ("距离相对误差", np.max(dist_rels) <= a.max_dist_rel,
             f"max {np.max(dist_rels) * 100:.2f}% <= {a.max_dist_rel * 100:.0f}%"),
        ]
        if not a.no_direction:
            if angles:
                checks.append(
                    ("方向角误差", np.max(angles) <= a.max_angle_deg,
                     f"max {np.max(angles):.3f}° <= {a.max_angle_deg}°")
                )
            else:
                checks.append(("方向角误差", False, "未收到方向数据"))

        for name, passed, detail in checks:
            print(f"  [{'PASS' if passed else 'FAIL'}] {name}: {detail}")
            ok = ok and passed

        print("=" * 64)
        print("PASS: 闭环测试通过" if ok else "FAIL: 闭环测试未通过")
        return 0 if ok else 1


def build_arg_parser():
    parser = argparse.ArgumentParser(
        description="标签瞄准闭环测试：校验检测位姿与瞄准方向",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--ground-truth-topic", default="/tag_aim_test/ground_truth")
    parser.add_argument("--markers-topic", default="/tag_aim_test/markers")
    parser.add_argument("--direction-topic", default="/tag_aim_test/control_direction")
    parser.add_argument("--should-control-topic", default="/tag_aim_test/should_control")
    parser.add_argument("--tag-id", type=int, default=0)
    parser.add_argument("--duration", type=float, default=15.0, help="校验时长（秒）")
    parser.add_argument("--min-samples", type=int, default=10, help="至少采到的样本数")
    parser.add_argument("--max-pos-mm", type=float, default=25.0, help="位置误差上限（mm）")
    parser.add_argument(
        "--max-dist-rel", type=float, default=0.05, help="距离相对误差上限（0~1）"
    )
    parser.add_argument(
        "--max-angle-deg", type=float, default=1.5, help="瞄准方向角误差上限（度）"
    )
    parser.add_argument(
        "--no-direction",
        action="store_true",
        help="只校验检测（不校验瞄准方向；适用于没跑 rmcs_executor 的场合）",
    )
    return parser


def main():
    parser = build_arg_parser()
    args = parser.parse_args()

    rclpy.init()
    node = ClosedLoopChecker(args)
    deadline = time.monotonic() + args.duration
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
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
