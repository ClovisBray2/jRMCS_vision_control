#!/usr/bin/env python3
"""视觉标签（ArUco）识别节点。

订阅相机图像（默认 /camera/image_raw），用 OpenCV ArUco 检测标签，并发布：
  - /tag_detect/annotated  sensor_msgs/Image   带检测框/三维轴的图像（Foxglove Image 面板）
  - /tag_detect/markers    MarkerArray         标签 3D 位姿（Foxglove 3D 面板，frame = camera 光学系）
  - TF: camera_link -> camera（光学系到机体系的旋转），使 3D 面板可用 base_link 作固定帧

用法（容器内，先 source ~/env_setup.bash）：
    python3 rmcs_ws/src/rmcs_camera_preview/scripts/tag_detect.py

可调参数（--ros-args -p 名称:=值）：
    image_topic     默认 /camera/image_raw
    dictionary      默认 DICT_4X4_50（cv2.aruco 的字典名）
    marker_size     标签边长（米），默认 0.1
    max_rate        最大处理帧率，默认 10.0
    camera_matrix   内参 9 元素（默认取 config.yaml 的标定值）
    distort_coeff   畸变 5 元素（默认取 config.yaml 的标定值）
    frame_id        标记所在坐标系，默认 camera（光学系）
    compressed_topic  压缩图话题，默认 /tag_detect/annotated/compressed
    compressed_fps    压缩图发送帧率（Foxglove Image 面板用，默认 15）
    jpeg_quality      压缩图 JPEG 质量，默认 75
    show_distance_window  在预览图中显示距离判定，默认 false
    distance_min_m / distance_max_m  距离区间，默认 4.8–5.2 米，含两端
    distance_status_topic  每帧发布距离判定的话题，默认留空

生成标签图片（打印用）：
    python3 -c "import cv2; d=cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50); \
                cv2.imwrite('/tmp/tag_id0.png', cv2.aruco.drawMarker(d, 0, 600))"
"""

import math

import cv2
import numpy as np

import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Bool
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


# --------------------------------------------------------------------------------------
# OpenCV ArUco 兼容层
# --------------------------------------------------------------------------------------
# 容器里是老版本 OpenCV（Dictionary_get / DetectorParameters_create / detectMarkers(...)），
# 新版（>=4.7）改用 getPredefinedDictionary / ArucoDetector / generateImageMarker。
# 两边都兼容，脚本在开发容器和宿主机上都能跑。


def make_dictionary(name):
    try:
        dict_id = getattr(cv2.aruco, name)
    except AttributeError as exc:
        raise RuntimeError(f"未知的 ArUco 字典名: {name}") from exc
    # 注意：优先用老 API（OpenCV <= 4.6 的 Dictionary_get）。
    # 4.6 里虽然也有 getPredefinedDictionary，但老路径的语义最稳。
    if hasattr(cv2.aruco, "Dictionary_get"):
        return cv2.aruco.Dictionary_get(dict_id)
    return cv2.aruco.getPredefinedDictionary(dict_id)


def make_detector_parameters():
    # 注意：OpenCV 4.6 里虽然存在 DetectorParameters 类，但直接 DetectorParameters()
    # 构造出来的对象是不完整的（访问属性/传给 detectMarkers 会直接段错误！），
    # 必须优先用 DetectorParameters_create()。4.7+ 才改成 DetectorParameters()。
    if hasattr(cv2.aruco, "DetectorParameters_create"):
        return cv2.aruco.DetectorParameters_create()
    return cv2.aruco.DetectorParameters()


def detect_markers(gray, dictionary, parameters):
    # detectMarkers（新旧版本都有）优先；万一某个版本没绑定它，再用 ArucoDetector。
    if hasattr(cv2.aruco, "detectMarkers"):
        corners, ids, _ = cv2.aruco.detectMarkers(gray, dictionary, parameters=parameters)
        return corners, ids
    corners, ids, _ = cv2.aruco.ArucoDetector(dictionary, parameters).detectMarkers(gray)
    return corners, ids


def estimate_pose_single_markers(corners, marker_size, camera_matrix, distort_coeff):
    """标签四角 -> (rvecs, tvecs)。旧版 OpenCV 直接用 estimatePoseSingleMarkers，
    新版（4.7~4.9 删掉了该函数）用 solvePnP 兜底。"""
    if hasattr(cv2.aruco, "estimatePoseSingleMarkers"):
        pose = cv2.aruco.estimatePoseSingleMarkers(
            corners, marker_size, camera_matrix, distort_coeff
        )
        return pose[0], pose[1]

    half = marker_size / 2.0
    object_points = np.array(
        [
            [-half, +half, 0.0],
            [+half, +half, 0.0],
            [+half, -half, 0.0],
            [-half, -half, 0.0],
        ],
        dtype=np.float32,
    )
    rvecs, tvecs = [], []
    for corner in corners:
        _, rvec, tvec = cv2.solvePnP(
            object_points, corner.reshape(4, 2), camera_matrix, distort_coeff
        )
        rvecs.append(rvec)
        tvecs.append(tvec)
    return rvecs, tvecs


def quaternion_from_rvec(rvec):
    """旋转向量 -> 四元数 (x, y, z, w)。"""
    r, _ = cv2.Rodrigues(np.array(rvec, dtype=np.float64).reshape(3, 1))
    m = r
    trace = m[0, 0] + m[1, 1] + m[2, 2]
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (m[2, 1] - m[1, 2]) / s
        y = (m[0, 2] - m[2, 0]) / s
        z = (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        w = (m[2, 1] - m[1, 2]) / s
        x = 0.25 * s
        y = (m[0, 1] + m[1, 0]) / s
        z = (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        w = (m[0, 2] - m[2, 0]) / s
        x = (m[0, 1] + m[1, 0]) / s
        y = 0.25 * s
        z = (m[1, 2] + m[2, 1]) / s
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
        w = (m[1, 0] - m[0, 1]) / s
        x = (m[0, 2] + m[2, 0]) / s
        y = (m[1, 2] + m[2, 1]) / s
        z = 0.25 * s
    return (x, y, z, w)


class TagDetect(Node):
    def __init__(self):
        super().__init__("tag_detect")

        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("dictionary", "DICT_4X4_50")
        self.declare_parameter("marker_size", 0.1)
        self.declare_parameter("max_rate", 10.0)
        self.declare_parameter(
            "camera_matrix",
            [
                # 与原标定 config.yaml 保持一致（fx/fy=1722/1725 @1440x1080），不做缩放
                1.722231837421459e03, 0.0, 7.013056440882832e02,
                0.0, 1.724876404292754e03, 5.645821718351237e02,
                0.0, 0.0, 1.0,
            ],
        )
        self.declare_parameter(
            "distort_coeff",
            [-0.064232403853946, -0.087667493884102, 0.0, 0.0, 0.792381808294582],
        )
        self.declare_parameter("calibration_width", 1440)
        self.declare_parameter("calibration_height", 1080)
        self.declare_parameter("annotated_topic", "/tag_detect/annotated")
        self.declare_parameter("markers_topic", "/tag_detect/markers")
        self.declare_parameter("frame_id", "camera")
        # Foxglove 看画面用：sensor_msgs/Image 会按原始像素走 websocket（720x540 一帧约 1.1MB），
        # 低帧率/高延迟；这里额外发一路 JPEG 压缩图（几十 KB/帧），Foxglove Image 面板选它。
        self.declare_parameter("compressed_topic", "")
        self.declare_parameter("compressed_fps", 10.0)
        self.declare_parameter("jpeg_quality", 75)
        self.show_distance_window = self.declare_parameter("show_distance_window", False).value
        self.distance_min_m = self.declare_parameter("distance_min_m", 4.8).value
        self.distance_max_m = self.declare_parameter("distance_max_m", 5.2).value
        if not 0.0 <= self.distance_min_m <= self.distance_max_m < math.inf:
            raise ValueError("distance_min_m 和 distance_max_m 必须为有限、非负且顺序正确的距离")

        self.image_topic = self.get_parameter("image_topic").value
        self.marker_size = float(self.get_parameter("marker_size").value)
        self.max_rate = max(float(self.get_parameter("max_rate").value), 1.0)
        self.frame_id = self.get_parameter("frame_id").value

        self.K = np.array(self.get_parameter("camera_matrix").value, dtype=np.float64).reshape(3, 3)
        self.D = np.array(self.get_parameter("distort_coeff").value, dtype=np.float64).reshape(-1)
        self.calib_w = int(self.get_parameter("calibration_width").value)
        self.calib_h = int(self.get_parameter("calibration_height").value)
        self.k_scaled = None

        dict_name = self.get_parameter("dictionary").value
        self.dictionary = make_dictionary(dict_name)
        self.params = make_detector_parameters()

        self.annotated_pub = self.create_publisher(
            Image, self.get_parameter("annotated_topic").value, 1
        )
        self.markers_pub = self.create_publisher(
            MarkerArray, self.get_parameter("markers_topic").value, 1
        )

        compressed_topic = self.get_parameter("compressed_topic").value
        if not compressed_topic:
            compressed_topic = (
                str(self.get_parameter("annotated_topic").value).rstrip("/") + "/compressed"
            )
        self.compressed_topic = compressed_topic
        self.compressed_fps = max(float(self.get_parameter("compressed_fps").value), 1.0)
        self.jpeg_quality = int(min(max(int(self.get_parameter("jpeg_quality").value), 1), 100))
        best_effort = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        status_topic = self.declare_parameter("distance_status_topic", "").value
        self.distance_status_pub = None
        if status_topic:
            status_qos = QoSProfile(
                depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, lifespan=Duration(seconds=0.25)
            )
            self.distance_status_pub = self.create_publisher(Bool, status_topic, status_qos)
        self.annotated_compressed_pub = self.create_publisher(
            CompressedImage, self.compressed_topic, best_effort
        )
        self.last_compressed_time = 0.0

        # 图像订阅用 BEST_EFFORT：既兼容 camera_preview 的 reliable 发布者，
        # 也兼容 /autoaim/annotated_image 这类 best_effort 发布者（可靠订阅者会收不到后者）。
        self.sub = self.create_subscription(Image, self.image_topic, self.on_image, best_effort)
        self.tf = TransformBroadcaster(self)

        self.last_process_time = 0.0
        self.last_ids = None
        self.scaled_notified = False

        self.get_logger().info(
            f"tag_detect 启动: image={self.image_topic}, dict={dict_name}, "
            f"size={self.marker_size} m -> {self.get_parameter('annotated_topic').value}, "
            f"{self.get_parameter('markers_topic').value}"
        )

    def on_image(self, msg: Image):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_process_time < 1.0 / self.max_rate:
            return
        self.last_process_time = now

        if msg.height <= 0 or msg.width <= 0:
            return

        # 兼容 bgr8 / rgb8 / mono8 三种图像编码
        if msg.encoding in ("bgr8", "") and len(msg.data) >= msg.height * msg.width * 3:
            img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3).copy()
        elif msg.encoding == "rgb8" and len(msg.data) >= msg.height * msg.width * 3:
            img = cv2.cvtColor(
                np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3),
                cv2.COLOR_RGB2BGR,
            )
        elif msg.encoding in ("mono8", "8UC1") and len(msg.data) >= msg.height * msg.width:
            gray_src = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width)
            img = cv2.cvtColor(gray_src, cv2.COLOR_GRAY2BGR)
        else:
            return
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)

        # 内参按「标定分辨率 -> 当前图像分辨率」等比缩放（fx/cx 按宽度、fy/cy 按高度）
        if msg.width != self.calib_w or msg.height != self.calib_h:
            sx = msg.width / float(self.calib_w)
            sy = msg.height / float(self.calib_h)
            k = self.K.copy()
            k[0, 0] *= sx  # fx
            k[0, 2] *= sx  # cx
            k[1, 1] *= sy  # fy
            k[1, 2] *= sy  # cy
            self.k_scaled = k
            if self.last_ids is None and not self.scaled_notified:
                self.scaled_notified = True
                self.get_logger().info(
                    f"图像 {msg.width}x{msg.height} 与标定 {self.calib_w}x{self.calib_h} 不同, "
                    f"已缩放内参 (sx={sx:.3f}, sy={sy:.3f})"
                )
        else:
            self.k_scaled = None
        K_use = self.k_scaled if self.k_scaled is not None else self.K

        corners, ids = detect_markers(gray, self.dictionary, self.params)

        out = img
        marker_array = MarkerArray()
        stamp = msg.header.stamp
        distances = []

        # 广播 camera_link -> camera（机体系 x-forward 到光学系 z-forward 的旋转），
        # 让 3D 面板能挂到 TF 上：R = [[0,0,1],[-1,0,0],[0,-1,0]]
        tf_msg = TransformStamped()
        tf_msg.header.stamp = stamp
        tf_msg.header.frame_id = "camera_link"
        tf_msg.child_frame_id = self.frame_id
        tf_msg.transform.rotation.x = 0.5
        tf_msg.transform.rotation.y = -0.5
        tf_msg.transform.rotation.z = 0.5
        tf_msg.transform.rotation.w = -0.5
        self.tf.sendTransform(tf_msg)

        if ids is not None and len(ids) > 0:
            # OpenCV 4.6 返回 (rvecs, tvecs, objPoints)，这里只取前两个
            rvecs, tvecs = estimate_pose_single_markers(
                corners, self.marker_size, K_use, self.D
            )
            cv2.aruco.drawDetectedMarkers(out, corners, ids)
            for i in range(len(ids)):
                # OpenCV 4.6：drawFrameAxes 在 cv2 顶层命名空间（不是 cv2.aruco）
                if hasattr(cv2, "drawFrameAxes"):
                    cv2.drawFrameAxes(out, K_use, self.D, rvecs[i], tvecs[i],
                                      self.marker_size * 0.5)
                else:
                    cv2.aruco.drawFrameAxes(out, K_use, self.D, rvecs[i], tvecs[i],
                                            self.marker_size * 0.5)
                # 在标签框上方画 id + 距离，直接显示在 ffplay / Foxglove 画面里
                tag_id = int(ids[i][0])
                dist = float(np.linalg.norm(np.array(tvecs[i]).reshape(3)))
                distances.append(dist)
                tl = corners[i][0][0]
                text = f"id={tag_id} {self.marker_size * 100:.1f}cm {dist:.2f}m"
                cv2.putText(out, text, (int(tl[0]), int(tl[1]) - 12),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0), 2, cv2.LINE_AA)
                marker = Marker()
                marker.header.frame_id = self.frame_id
                marker.header.stamp = stamp
                marker.ns = "tag"
                marker.id = int(ids[i][0])
                marker.type = Marker.CUBE
                marker.action = Marker.ADD
                marker.pose.position.x = float(tvecs[i][0][0])
                marker.pose.position.y = float(tvecs[i][0][1])
                marker.pose.position.z = float(tvecs[i][0][2])
                q = quaternion_from_rvec(rvecs[i])
                marker.pose.orientation.x = q[0]
                marker.pose.orientation.y = q[1]
                marker.pose.orientation.z = q[2]
                marker.pose.orientation.w = q[3]
                marker.scale.x = self.marker_size
                marker.scale.y = self.marker_size
                marker.scale.z = self.marker_size * 0.05
                marker.color.r = 0.1
                marker.color.g = 1.0
                marker.color.b = 0.1
                marker.color.a = 0.8
                marker_array.markers.append(marker)

                # 标签上方显示 id + 距离的文本标记（Foxglove 3D 里直接可见）
                text = Marker()
                text.header.frame_id = self.frame_id
                text.header.stamp = stamp
                text.ns = "tag_text"
                text.id = int(ids[i][0])
                text.type = Marker.TEXT_VIEW_FACING
                text.action = Marker.ADD
                text.pose.position.x = float(tvecs[i][0][0])
                text.pose.position.y = float(tvecs[i][0][1])
                text.pose.position.z = float(tvecs[i][0][2]) - self.marker_size * 0.5 - 0.03
                text.pose.orientation.w = 1.0
                text.scale.z = self.marker_size * 0.6
                text.color.r = 1.0
                text.color.g = 1.0
                text.color.b = 1.0
                text.color.a = 1.0
                text.text = f"id={int(ids[i][0])} {self.marker_size * 100:.1f}cm {dist:.2f}m"
                marker_array.markers.append(text)

            ids_now = [int(i) for i in ids.flatten()]
            if ids_now != self.last_ids:
                self.get_logger().info(
                    "识别到标签: "
                    + ", ".join(f"id={i} d={d:.2f}m" for i, d in zip(ids_now, distances))
                )
                self.last_ids = ids_now
        else:
            if self.last_ids is not None:
                self.get_logger().info("视野内没有标签")
                self.last_ids = None

        if self.show_distance_window or self.distance_status_pub is not None:
            in_range = any(
                self.distance_min_m <= distance <= self.distance_max_m for distance in distances
            )
            if self.distance_status_pub is not None:
                self.distance_status_pub.publish(Bool(data=in_range))
            if self.show_distance_window:
                self.draw_distance_window(out, bool(distances), in_range)
        self.annotated_pub.publish(self.to_image_msg(out, stamp, "bgr8"))
        self.markers_pub.publish(marker_array)
        self.publish_compressed(out, stamp)

    def draw_distance_window(self, mat, has_tag, in_range):
        if not has_tag:
            status, color = "NO TAG", (230, 230, 230)
        elif in_range:
            status, color = "IN RANGE", (80, 235, 100)
        else:
            status, color = "OUT OF RANGE", (70, 170, 255)

        label = f"{self.distance_min_m:g}-{self.distance_max_m:g} m: {status}"
        font = cv2.FONT_HERSHEY_SIMPLEX
        (width, height), baseline = cv2.getTextSize(label, font, 0.6, 1)
        cv2.rectangle(mat, (8, 8), (width + 24, height + baseline + 24), (20, 20, 20), cv2.FILLED)
        cv2.putText(mat, label, (16, height + 16), font, 0.6, color, 1, cv2.LINE_AA)

    def publish_compressed(self, mat, stamp):
        """节流发送 JPEG 压缩图，供 Foxglove 的 Image 面板低带宽查看。"""
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_compressed_time < 1.0 / self.compressed_fps:
            return
        self.last_compressed_time = now

        ok, encoded = cv2.imencode(
            ".jpg", mat, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality]
        )
        if not ok:
            return
        msg = CompressedImage()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        msg.format = "jpeg"
        msg.data = encoded.tobytes()
        self.annotated_compressed_pub.publish(msg)

    def to_image_msg(self, mat, stamp, encoding):
        msg = Image()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        msg.height = int(mat.shape[0])
        msg.width = int(mat.shape[1])
        msg.encoding = encoding
        msg.is_bigendian = 0
        msg.step = int(mat.shape[1] * 3)
        msg.data = mat.tobytes()
        return msg


def main():
    rclpy.init()
    node = TagDetect()
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
