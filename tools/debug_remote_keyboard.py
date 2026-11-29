#!/usr/bin/env python3
# 调试专用：无遥控器时用键盘充当遥控器，驱动 rmcs 的虚拟遥控源 DebugRemote。
#
# 按键：
#   v   开 / 关摩擦轮
#   b   开始 / 停止出弹（是否真的出弹由 C++ 侧 /gimbal/friction_ready 决定）
#   0   全部停止
#   Ctrl-C 退出（退出前自动急停）
#
# 终端没有"按键松开"事件，所以这里全部用"按一下切换"，不依赖按住。
#
# 发布话题（由 DebugRemote 消费）：
#   /debug/remote/friction   std_msgs/Bool  → keyboard.v
#   /debug/remote/attack     std_msgs/Bool  → mouse.left + 左拨杆 DOWN
#   /debug/remote/stop       std_msgs/Bool  → 双拨杆 DOWN（reset_all_controls）
#
# 用法（先 source install/setup.bash）：
#   python3 tools/debug_remote_keyboard.py

import select
import sys
import termios
import time
import tty

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool

# 按住时终端会连续发同一个字符，用时间去抖，避免一次按压触发多次切换
TOGGLE_DEBOUNCE_SEC = 0.35
STOP_HOLD_SEC = 0.30


class KeyRemote(Node):
    def __init__(self):
        super().__init__('debug_remote_keyboard')
        self.friction_pub = self.create_publisher(Bool, '/debug/remote/friction', 1)
        self.attack_pub = self.create_publisher(Bool, '/debug/remote/attack', 1)
        self.stop_pub = self.create_publisher(Bool, '/debug/remote/stop', 1)

        self.friction = False
        self.attack = False
        self.last_toggle_time = 0.0
        self.stop_until = 0.0

        self.create_timer(0.05, self.publish)

    def publish(self):
        stopped = time.monotonic() < self.stop_until
        self.stop_pub.publish(Bool(data=stopped))
        self.friction_pub.publish(Bool(data=self.friction and not stopped))
        self.attack_pub.publish(Bool(data=self.attack and not stopped))

    def debounced(self, now):
        if now - self.last_toggle_time < TOGGLE_DEBOUNCE_SEC:
            return False
        self.last_toggle_time = now
        return True

    def toggle_friction(self, now):
        if not self.debounced(now):
            return
        if self.friction:
            self.friction = False
            self.attack = False
            self.stop_until = now + STOP_HOLD_SEC
            print('摩擦轮：关')
        else:
            self.friction = True
            print('摩擦轮：开')

    def toggle_attack(self, now):
        if not self.debounced(now):
            return
        # 摩擦轮是否就绪由 C++ 侧的 /gimbal/friction_ready 判定（未就绪时 allowance 自动为 0）。
        # 这里不再用脚本自己维护的 self.friction 判断：两边各自翻转，一旦相位错开就永远对不上，
        # 会导致“摩擦轮明明在转，但按 b 被脚本拦下”。
        self.attack = not self.attack
        print('出弹：' + ('开' if self.attack else '关'))

    def stop_all(self):
        self.friction = False
        self.attack = False
        self.stop_until = time.monotonic() + STOP_HOLD_SEC
        print('全部停止')


def main():
    rclpy.init()
    node = KeyRemote()
    fd = sys.stdin.fileno()
    old_attr = termios.tcgetattr(fd)
    tty.setcbreak(fd)
    print('v = 开/关摩擦轮    b = 开始/停止出弹    0 = 全部停止    Ctrl-C = 退出')
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)
            if select.select([sys.stdin], [], [], 0.05)[0]:
                key = sys.stdin.read(1)
                now = time.monotonic()
                if key == 'v':
                    node.toggle_friction(now)
                elif key == 'b':
                    node.toggle_attack(now)
                elif key == '0':
                    node.stop_all()
    except KeyboardInterrupt:
        pass
    finally:
        node.friction = False
        node.attack = False
        for _ in range(20):
            node.stop_pub.publish(Bool(data=True))
            rclpy.spin_once(node, timeout_sec=0.01)
        termios.tcsetattr(fd, termios.TCSADRAIN, old_attr)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
