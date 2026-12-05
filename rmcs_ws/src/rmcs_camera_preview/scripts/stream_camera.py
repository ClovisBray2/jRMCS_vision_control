#!/usr/bin/env python3
"""把 /camera/image_raw 重新封装成 RTP/JPEG 流（默认 127.0.0.1:5000），
供宿主机 ffplay / VLC / GStreamer 直接观看。

与自瞄的 RTP 调试流互不影响：本节点只做「图像 -> RTP」转发，不跑任何检测，
因此 CPU 占用很低，适合单纯看相机画面。

用法（容器内，先 source ~/env_setup.bash）：
    python3 rmcs_ws/src/rmcs_camera_preview/scripts/stream_camera.py

宿主机观看：
    ffplay -protocol_whitelist file,udp,rtp -i /home/clovisbray/jRMCS/foxglove/auto_aim.sdp

参数（--ros-args -p 名称:=值）：
    image_topic  默认 /camera/image_raw
    host         发送目标，默认 127.0.0.1（本机播放用）
    port         默认 5000
    fps          默认 30（推流帧率）
    scale        默认 1（降采样倍数，1=原样；输入已是 720p）
    quality      JPEG 质量 0-100，默认 85
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

import cv2
import numpy as np


class CameraStreamer(Node):
    def __init__(self):
        super().__init__("camera_streamer")

        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("host", "127.0.0.1")
        self.declare_parameter("port", 5000)
        self.declare_parameter("fps", 30)
        self.declare_parameter("scale", 1)
        self.declare_parameter("quality", 85)

        self.image_topic = self.get_parameter("image_topic").value
        self.host = self.get_parameter("host").value
        self.port = int(self.get_parameter("port").value)
        self.fps = max(int(self.get_parameter("fps").value), 1)
        self.scale = max(int(self.get_parameter("scale").value), 1)
        self.quality = int(self.get_parameter("quality").value)

        self.writer = None
        self.frame_count = 0
        self.last_log_time = self.get_clock().now().nanoseconds * 1e-9

        self.sub = self.create_subscription(Image, self.image_topic, self.on_image, 1)

        self.get_logger().info(
            f"camera_streamer 启动: {self.image_topic} -> rtp://{self.host}:{self.port} "
            f"(fps={self.fps}, scale={self.scale}, quality={self.quality})"
        )

    def make_pipeline(self, width, height):
        return (
            f"appsrc ! videoconvert "
            f"! video/x-raw,format=YUY2,width={width},height={height},framerate={self.fps}/1 "
            f"! jpegenc quality={self.quality} ! rtpjpegpay "
            f"! udpsink host={self.host} port={self.port}"
        )

    def on_image(self, msg: Image):
        if msg.height <= 0 or msg.width <= 0:
            return
        if len(msg.data) < msg.height * msg.width * 3:
            return

        img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)

        if self.scale > 1:
            img = img[:: self.scale, :: self.scale]
        img = np.ascontiguousarray(img)

        if self.writer is None:
            w, h = img.shape[1], img.shape[0]
            pipeline = self.make_pipeline(w, h)
            self.writer = cv2.VideoWriter(
                pipeline, cv2.CAP_GSTREAMER, 0, float(self.fps), (w, h), True
            )
            if not self.writer.isOpened():
                self.get_logger().error(
                    f"GStreamer 管道打开失败: {pipeline}"
                )
                self.writer = None
                return
            self.get_logger().info(f"推流管道已打开: {w}x{h} @ {self.fps}fps")

        self.writer.write(img)
        self.frame_count += 1

        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_log_time >= 5.0:
            self.get_logger().info(
                f"推流中: {self.frame_count / 5.0:.1f} fps（{self.writer is not None}）"
            )
            self.frame_count = 0
            self.last_log_time = now


def main():
    rclpy.init()
    node = CameraStreamer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    if node.writer is not None:
        node.writer.release()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
