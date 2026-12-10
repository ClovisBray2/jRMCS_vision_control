#!/usr/bin/env python3
# 调试专用：无遥控器时用键盘充当遥控器，驱动 rmcs 的虚拟遥控源 DebugRemote。
#
# 按键：
#   v   开 / 关摩擦轮
#   b   开始 / 停止出弹（是否真的出弹由 C++ 侧 /gimbal/friction_ready 决定）
#   w   按住：pitch 向上（松开后自动停止）
#   s   按住：pitch 向下（松开后自动停止）
#   a   按住：yaw 向左
#   d   按住：yaw 向右
#   0   全部停止
#   Ctrl-C 退出（退出前自动急停）
#
# 终端没有"按键松开"事件：v/b/0 用"按一下切换"；w/s 用按键自动重复实现"按住"，
# 停止按键后约 0.25 秒自动归零。
#
# 发布话题（由 DebugRemote 消费）：
#   /debug/remote/friction        std_msgs/Bool    → keyboard.v
#   /debug/remote/attack          std_msgs/Bool    → mouse.left + 左拨杆 DOWN
#   /debug/remote/stop            std_msgs/Bool    → 双拨杆 DOWN（reset_all_controls）
#   /debug/remote/joystick_pitch  std_msgs/Float64 → 虚拟左摇杆 x 轴（pitch 目标）
#   /debug/remote/joystick_yaw    std_msgs/Float64 → 虚拟左摇杆 y 轴（yaw 目标）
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
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from std_msgs.msg import Bool, Float64

# 终端按住一个键会以约 30Hz 连续重复发送同一个字符。
# 这里用"静默期"消抖：每收到一个字符就把可接受窗口往后推，
# 只有停止按键（静默）之后的下一次按键才会被接受，
# 从而保证"按一下 = 切换一次"，按住不放不会来回翻转。
KEY_QUIET_SEC = 0.25
# w/s/a/d 的"按一下 = 走一步"消抖：按住时的自动重复字符会不断刷新窗口，
# 因此按住只算一次，松开再按才会走下一步。
KEY_STEP_DEBOUNCE_SEC = 0.12
STOP_HOLD_SEC = 0.30
# pitch 摇杆值：0.1 → 约 0.4 rad/s 的目标角速度
PITCH_AXIS_VALUE = 0.1
PITCH_HOLD_SEC = 0.30
# yaw 用 0.1 时目标只有 0.4 rad/s，叠加 0.25 N·m 限幅和静摩擦几乎推不动，
# 调到 0.3（约 1.2 rad/s），按住 0.4 s 约转 20°+，肉眼可见。
YAW_AXIS_VALUE = 0.3
YAW_HOLD_SEC = 0.40

# 状态变化时连发几次，避免 best_effort 订阅在握手瞬间丢掉单帧
BURST_COUNT = 3
BURST_GAP_SEC = 0.05


class KeyRemote(Node):
    def __init__(self):
        super().__init__('debug_remote_keyboard')
        # DebugRemote 的订阅是 BEST_EFFORT，发布端必须匹配；否则松手后的 0 可能被丢掉，
        # 摇杆会停在最后的非零值（实测会导致目标一直移动）。
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST, depth=1)
        self.friction_pub = self.create_publisher(Bool, '/debug/remote/friction', qos)
        self.attack_pub = self.create_publisher(Bool, '/debug/remote/attack', qos)
        self.stop_pub = self.create_publisher(Bool, '/debug/remote/stop', qos)
        self.pitch_pub = self.create_publisher(Float64, '/debug/remote/joystick_pitch', qos)
        self.yaw_pub = self.create_publisher(Float64, '/debug/remote/joystick_yaw', qos)

        self.friction = False
        self.attack = False
        self.accept_after = 0.0
        self.last_step = {}
        self.stop_until = 0.0
        self.pitch_axis = 0.0
        self.pitch_until = 0.0
        self.yaw_axis = 0.0
        self.yaw_until = 0.0

        # 周期性重发当前状态，作为心跳（50 Hz，目标值更新更细）
        self.create_timer(0.02, self.publish)

    def publish(self):
        now = time.monotonic()
        if now >= self.pitch_until:
            self.pitch_axis = 0.0
        if now >= self.yaw_until:
            self.yaw_axis = 0.0
        stopped = now < self.stop_until
        self.stop_pub.publish(Bool(data=stopped))
        self.friction_pub.publish(Bool(data=self.friction and not stopped))
        self.attack_pub.publish(Bool(data=self.attack and not stopped))
        self.pitch_pub.publish(Float64(data=0.0 if stopped else self.pitch_axis))
        self.yaw_pub.publish(Float64(data=0.0 if stopped else self.yaw_axis))

    def burst(self):
        for _ in range(BURST_COUNT):
            self.publish()
            time.sleep(BURST_GAP_SEC)

    def key_accepted(self, now):
        if now < self.accept_after:
            # 按住不放产生的重复字符：忽略，但继续延后窗口
            self.accept_after = now + KEY_QUIET_SEC
            return False
        self.accept_after = now + KEY_QUIET_SEC
        return True

    def toggle_friction(self, now):
        if not self.key_accepted(now):
            return
        if self.friction:
            self.friction = False
            self.attack = False
            self.stop_until = now + STOP_HOLD_SEC
            print('摩擦轮：关（并停止出弹）')
        else:
            self.friction = True
            print('摩擦轮：开')
        self.burst()

    def toggle_attack(self, now):
        if not self.key_accepted(now):
            return
        # 摩擦轮是否就绪由 C++ 侧的 /gimbal/friction_ready 判定（未就绪时 allowance 自动为 0）。
        # 这里不用脚本自己维护的 self.friction 判断：两边各自翻转，一旦相位错开就永远对不上，
        # 会导致“摩擦轮明明在转，但按 b 被脚本拦下”。
        self.attack = not self.attack
        print('出弹：' + ('开' if self.attack else '关'))
        self.burst()

    def stop_all(self, now):
        if not self.key_accepted(now):
            return
        self.friction = False
        self.attack = False
        self.stop_until = now + STOP_HOLD_SEC
        self.pitch_axis = 0.0
        self.pitch_until = 0.0
        self.yaw_axis = 0.0
        self.yaw_until = 0.0
        print('全部停止')
        self.burst()

    def step_accepted(self, key, now):
        """按一下 = 一步。按住时自动重复的字符只会刷新窗口，不会重复触发。"""
        if now - self.last_step.get(key, 0.0) < KEY_STEP_DEBOUNCE_SEC:
            self.last_step[key] = now
            return False
        self.last_step[key] = now
        return True

    def pitch_up(self, now):
        if not self.step_accepted('w', now):
            return
        print('pitch ↑')
        # DebugRemote::set_joystick_pitch 内部会再取反一次，这里发负值才能让 W = 抬枪
        self.pitch_axis = -PITCH_AXIS_VALUE
        self.pitch_until = now + PITCH_HOLD_SEC

    def pitch_down(self, now):
        if not self.step_accepted('s', now):
            return
        print('pitch ↓')
        self.pitch_axis = PITCH_AXIS_VALUE
        self.pitch_until = now + PITCH_HOLD_SEC

    def yaw_left(self, now):
        if not self.step_accepted('a', now):
            return
        print('yaw ←')
        self.yaw_axis = YAW_AXIS_VALUE
        self.yaw_until = now + YAW_HOLD_SEC

    def yaw_right(self, now):
        if not self.step_accepted('d', now):
            return
        print('yaw →')
        self.yaw_axis = -YAW_AXIS_VALUE
        self.yaw_until = now + YAW_HOLD_SEC


def main():
    rclpy.init()
    node = KeyRemote()
    fd = sys.stdin.fileno()
    old_attr = termios.tcgetattr(fd)
    tty.setcbreak(fd)
    print('v = 开/关摩擦轮    b = 开始/停止出弹    w/s = pitch    a/d = yaw    0 = 全部停止    Ctrl-C = 退出')
    print('（全部按键都是"按一下走一步"；w/s/a/d 按住不会连续动，松开再按才走下一步）')
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)
            if select.select([sys.stdin], [], [], 0.02)[0]:
                key = sys.stdin.read(1)
                now = time.monotonic()
                if key == 'v':
                    node.toggle_friction(now)
                elif key == 'b':
                    node.toggle_attack(now)
                elif key == 'w':
                    node.pitch_up(now)
                elif key == 's':
                    node.pitch_down(now)
                elif key == 'a':
                    node.yaw_left(now)
                elif key == 'd':
                    node.yaw_right(now)
                elif key == '0':
                    node.stop_all(now)
    except KeyboardInterrupt:
        pass
    finally:
        node.friction = False
        node.attack = False
        node.pitch_axis = 0.0
        node.yaw_axis = 0.0
        for _ in range(20):
            try:
                node.stop_pub.publish(Bool(data=True))
                node.pitch_pub.publish(Float64(data=0.0))
                node.yaw_pub.publish(Float64(data=0.0))
                rclpy.spin_once(node, timeout_sec=0.01)
            except Exception:
                break   # Ctrl-C 时上下文可能已失效，别再刷 traceback
        termios.tcsetattr(fd, termios.TCSADRAIN, old_attr)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
