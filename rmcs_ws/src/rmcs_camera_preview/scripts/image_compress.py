#!/usr/bin/env python3
"""把 sensor_msgs/Image 转成 sensor_msgs/CompressedImage（JPEG/PNG），给 Foxglove 看。

【为什么要转】
Foxglove Studio 的 Image 面板直接订阅 sensor_msgs/Image 时，每帧都按原始像素
经 websocket 传给浏览器：720x540 bgr8 一帧约 1.1 MB，30 fps 就是 ~35 MB/s，
在 MiniPC（尤其再经过 WiFi）上会表现为画面帧率极低、延迟极高。
转成 JPEG 后一帧只有几十 KB（约 1/20~1/50），同样画面带宽降到几 MB/s，
Image 面板明显流畅。

Foxglove Image 面板支持压缩图（`jpeg/jpg/png/webp/avif`），
订阅本节点发布的 `/xxx/compressed` 即可。

用法（容器内，先 source ~/env_setup.bash）：
    foxglove-image /camera/image_raw            # 相机原图（无标注）
    foxglove-image /tag_detect/annotated        # 标签识别画面（tag_detect.py 自带压缩，一般不需要再跑）
    foxglove-image /autoaim/annotated_image     # 装甲板自瞄画面
    foxglove-image /tag_impact/annotated        # 复写纸点迹统计画面（自带压缩，一般不需要再跑）

或直接：
    python3 image_compress.py --ros-args \\
        -p input_topic:=/camera/image_raw -p output_topic:=/camera/image_raw/compressed \\
        -p fps:=10 -p scale:=1 -p quality:=75

参数：
    input_topic   输入原始图像话题，默认 /camera/image_raw
    output_topic  输出压缩图话题；留空 = 输入话题 + "/compressed"
    fps           推流帧率（只用来节流，默认 10；Foxglove 里 10fps 看画面通常足够）
    scale         编码前降采样倍数（1/2/4…，默认 1；调大更省带宽）
    quality       JPEG 质量 0-100，默认 75
    format        "jpeg"（默认）或 "png"

QoS：输入用 BEST_EFFORT（兼容 /autoaim/annotated_image 这类 best_effort 发布者），
输出也用 BEST_EFFORT + depth 1（图像流不需要可靠重传，避免积压）。
"""

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from sensor_msgs.msg import CompressedImage, Image


def best_effort(depth=1):
    return QoSProfile(depth=depth, reliability=ReliabilityPolicy.BEST_EFFORT)


class ImageCompressor(Node):
    def __init__(self):
        super().__init__("image_compress")

        self.declare_parameter("input_topic", "/camera/image_raw")
        self.declare_parameter("output_topic", "")
        self.declare_parameter("fps", 10.0)
        self.declare_parameter("scale", 1)
        self.declare_parameter("quality", 75)
        self.declare_parameter("format", "jpeg")

        self.input_topic = self.get_parameter("input_topic").value
        self.output_topic = self.get_parameter("output_topic").value or (
            self.input_topic.rstrip("/") + "/compressed"
        )
        self.fps = max(float(self.get_parameter("fps").value), 1.0)
        self.scale = max(int(self.get_parameter("scale").value), 1)
        self.quality = int(np.clip(int(self.get_parameter("quality").value), 1, 100))
        fmt = str(self.get_parameter("format").value).lower()
        if fmt not in ("jpeg", "jpg", "png"):
            raise RuntimeError(f"不支持的 format: {fmt}（只支持 jpeg/jpg/png）")
        self.encoding_ext = ".jpg" if fmt in ("jpeg", "jpg") else ".png"
        self.encoding_name = "jpeg" if fmt in ("jpeg", "jpg") else "png"
        self.encode_params = (
            [cv2.IMWRITE_JPEG_QUALITY, self.quality]
            if self.encoding_name == "jpeg"
            else [cv2.IMWRITE_PNG_COMPRESSION, 3]
        )

        self.last_time = 0.0
        self.frame_count = 0

        self.publisher = self.create_publisher(CompressedImage, self.output_topic, best_effort(1))
        self.subscription = self.create_subscription(
            Image, self.input_topic, self.on_image, best_effort(1)
        )

        self.get_logger().info(
            f"image_compress 启动: {self.input_topic} -> {self.output_topic} "
            f"({self.encoding_name}, fps={self.fps}, scale={self.scale}, quality={self.quality})"
        )

    def on_image(self, msg: Image):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_time < 1.0 / self.fps:
            return
        self.last_time = now

        if msg.height <= 0 or msg.width <= 0:
            return

        if msg.encoding in ("bgr8", "rgb8"):
            image = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
            if msg.encoding == "rgb8":
                image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        elif msg.encoding in ("mono8", "8UC1"):
            image = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width)
        else:
            self.get_logger().warn(
                f"不支持的编码 {msg.encoding}（只支持 bgr8/rgb8/mono8）",
                throttle_duration_sec=5.0,
            )
            return

        image = np.ascontiguousarray(image)
        if self.scale > 1:
            image = np.ascontiguousarray(image[:: self.scale, :: self.scale])

        ok, encoded = cv2.imencode(self.encoding_ext, image, self.encode_params)
        if not ok:
            self.get_logger().warn("JPEG/PNG 编码失败", throttle_duration_sec=5.0)
            return

        out = CompressedImage()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = msg.header.frame_id
        out.format = self.encoding_name
        out.data = encoded.tobytes()
        self.publisher.publish(out)

        self.frame_count += 1
        if self.frame_count % 100 == 0:
            self.get_logger().info(
                f"已编码 {self.frame_count} 帧，最近一帧 {len(out.data) / 1024.0:.1f} KB"
            )


def main():
    rclpy.init()
    node = ImageCompressor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
