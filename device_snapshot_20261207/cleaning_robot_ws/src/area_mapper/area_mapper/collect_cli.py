#!/usr/bin/env python3
"""Keyboard helper for area collection commands."""

from __future__ import annotations

import select
import sys
import termios
import tty

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from cleaning_robot_common.config import TOPIC_AREA_CMD, TOPIC_AREA_STATUS


class CollectCli(Node):
    def __init__(self) -> None:
        super().__init__("area_mapper_cli")
        self._pub = self.create_publisher(String, TOPIC_AREA_CMD, 10)
        self._status = ""
        self._sub = self.create_subscription(String, TOPIC_AREA_STATUS, self._cb_status, 10)

    def _cb_status(self, msg: String) -> None:
        self._status = msg.data

    def send(self, cmd: str) -> None:
        self._pub.publish(String(data=cmd))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CollectCli()
    old = termios.tcgetattr(sys.stdin)
    tty.setraw(sys.stdin.fileno())
    try:
        print("b=boundary n=nogo s=save x=stop r=reset q=quit")
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            if select.select([sys.stdin], [], [], 0.05)[0]:
                key = sys.stdin.read(1).lower()
                if key == "b":
                    node.send("START_BOUNDARY")
                elif key == "n":
                    node.send("START_NOGO")
                elif key == "s":
                    node.send("SAVE")
                elif key == "x":
                    node.send("STOP_RECORD")
                elif key == "r":
                    node.send("RESET")
                elif key == "q":
                    break
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
