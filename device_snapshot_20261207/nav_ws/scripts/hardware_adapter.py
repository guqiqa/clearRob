#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
安全层出口适配器（过渡链路）：/safety/safe_motion_command -> /cmd_vel

定位：正式方案里应由底盘驱动直接消费 SafeMotionCommand；在 C++ 底盘链路
完成替换前，本适配器是唯一允许把安全层指令送到 /cmd_vel 的进程。

硬性规则：
  * publish_cmd_vel 默认 false（纯干跑，不发布任何速度）；
    true 时也必须先通过下面的全部校验才转发，否则发布零速。
  * 校验：enable=true、stop_required=false、emergency_stop=false、
    消息序号单调递增（安全层重启后 0.5 s 重新建立基线）、
    消息年龄（单调时钟）<= min(command_timeout_s, msg.ttl_s)。
  * 所有看门狗一律使用 time.monotonic()，系统时间被 NTP 校准/回拨也不会让
    安全超时失效。
  * 退出时发布零速。
"""
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from navigation_interfaces.msg import SafeMotionCommand

RESET_SEQUENCE_GAP_S = 0.5   # 安全层重启(序号回退)后的重新建链时间
LOG_REJECT_EVERY_S = 2.0


class HardwareAdapter(Node):
    def __init__(self):
        super().__init__('hardware_adapter')
        self.declare_parameter('publish_cmd_vel', False)
        self.declare_parameter('safety_command_topic', '/safety/safe_motion_command')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('command_timeout_s', 0.30)
        self.declare_parameter('publish_rate_hz', 20.0)

        self.publish_enabled = bool(self.get_parameter('publish_cmd_vel').value)
        self.timeout = float(self.get_parameter('command_timeout_s').value)
        rate = float(self.get_parameter('publish_rate_hz').value)
        safety_topic = str(self.get_parameter('safety_command_topic').value)
        cmd_topic = str(self.get_parameter('cmd_vel_topic').value)
        self.cmd_topic = cmd_topic

        self.cmd = None
        self.cmd_time = 0.0            # monotonic arrival time
        self.last_sequence = None
        self.last_accept_time = 0.0
        self.last_state = None
        self.reject_count = 0
        self.last_reject_log = 0.0

        self.pub = None
        if self.publish_enabled:
            self.pub = self.create_publisher(Twist, cmd_topic, 10)
        self.create_subscription(SafeMotionCommand, safety_topic, self.on_cmd, 10)
        self.create_timer(1.0 / max(rate, 1.0), self.tick)

        if self.publish_enabled:
            self.get_logger().warn(
                'hardware_adapter: publish_cmd_vel=true -> %s（仅允许轮子离地的台架测试）' % cmd_topic)
        else:
            self.get_logger().info(
                'hardware_adapter: publish_cmd_vel=false -> 干跑模式，不发布 %s' % cmd_topic)

    # ------------------------------------------------------------------ input
    def on_cmd(self, msg):
        now = time.monotonic()
        # 序号校验：重复/过期序号拒收；若持续拒收超过 RESET_SEQUENCE_GAP_S
        # （安全层重启后序号回退），重新建立基线，避免永久停摆。
        if self.last_sequence is not None and msg.sequence <= self.last_sequence:
            if now - self.last_accept_time < RESET_SEQUENCE_GAP_S:
                self.reject_count += 1
                self._log_reject(now, 'stale_sequence', msg.sequence)
                return
        self.cmd = msg
        self.cmd_time = now
        self.last_accept_time = now
        self.last_sequence = msg.sequence
        state = (bool(msg.enable), bool(msg.stop_required), bool(msg.emergency_stop))
        if state != self.last_state:
            self.last_state = state
            self.get_logger().info(
                'safe_cmd enable=%s stop=%s estop=%s source=%s seq=%d reason=%s' %
                (state[0], state[1], state[2], msg.source, msg.sequence, msg.reason))

    def _log_reject(self, now, reason, seq):
        if now - self.last_reject_log >= LOG_REJECT_EVERY_S:
            self.last_reject_log = now
            self.get_logger().warn('reject safe_cmd: reason=%s seq=%s rejected_total=%d' %
                                   (reason, seq, self.reject_count))

    # ----------------------------------------------------------------- output
    def _accepted_motion(self, now):
        """返回 (ok, reason)。ok 时才允许把速度转发到 /cmd_vel。"""
        if self.cmd is None:
            return False, 'no_command'
        age = now - self.cmd_time
        ttl = self.timeout
        if float(self.cmd.ttl_s) > 0.0:
            ttl = min(ttl, float(self.cmd.ttl_s))
        if age > ttl:
            return False, 'ttl_expired'
        if not self.cmd.enable:
            return False, 'disabled'
        if self.cmd.stop_required:
            return False, 'stop_required'
        if self.cmd.emergency_stop:
            return False, 'emergency_stop'
        return True, 'ok'

    def tick(self):
        if self.pub is None:
            return
        now = time.monotonic()
        out = Twist()
        ok, reason = self._accepted_motion(now)
        if ok:
            out.linear.x = float(self.cmd.linear_x)
            out.angular.z = float(self.cmd.angular_z)
        self.pub.publish(out)

    def publish_zero(self):
        if self.pub is None:
            return
        try:
            self.pub.publish(Twist())
        except Exception:
            pass


def main():
    rclpy.init()
    node = HardwareAdapter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.publish_zero()
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
