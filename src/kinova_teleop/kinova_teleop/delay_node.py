"""Canal de comunicaciones simulado: retardo, jitter y pérdidas en ambos sentidos."""
import time

import rclpy
from geometry_msgs.msg import PoseStamped, WrenchStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray, Header

from .core import DelayLine
from .world import OBJECTS

UP = [('/op/target', '/teleop/target', PoseStamped),
      ('/op/gripper', '/teleop/gripper', Float64)]
DOWN = [('/remote/ee_pose', '/op/ee_pose', PoseStamped),
        ('/remote/joint_states', '/op/joint_states', JointState),
        ('/remote/ee_force', '/op/ee_force', WrenchStamped),
        ('/remote/echo', '/op/echo', Header)]
DOWN += [(f'/remote/objects/{n}', f'/op/objects/{n}', PoseStamped) for n in OBJECTS]


class DelayNode(Node):
    def __init__(self):
        super().__init__('delay_channel')
        p = lambda name: self.declare_parameter(name, 0.0).value
        self.cfg = [p('delay_ms'), p('jitter_ms'), p('loss_percent')]  # retardo por sentido
        self.lines = []
        for src, dst, kind in UP + DOWN:
            pub = self.create_publisher(kind, dst, 10)
            line = DelayLine()
            self.lines.append((line, pub))
            self.create_subscription(kind, src, lambda m, line=line: self.push(line, m), 10)
        self.create_subscription(Float64MultiArray, '/op/channel_config', self.on_cfg, 1)
        self.create_timer(0.002, self.flush)

    def on_cfg(self, msg):
        if len(msg.data) == 3:
            self.cfg = list(msg.data)

    def push(self, line, msg):
        delay, jitter, loss = self.cfg
        line.push(msg, time.monotonic(), delay / 1000, jitter / 1000, loss / 100)
        if delay == 0 and jitter == 0:
            self.flush()

    def flush(self):
        now = time.monotonic()
        for line, pub in self.lines:
            for msg in line.pop_ready(now):
                pub.publish(msg)


def main():
    rclpy.init()
    try:
        rclpy.spin(DelayNode())
    except KeyboardInterrupt:
        pass
