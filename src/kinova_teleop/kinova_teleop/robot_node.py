"""Lado REMOTO (junto al robot): lazo de pose, seguridad y telemetría."""
import time

import numpy as np
import rclpy
import tf2_ros
from geometry_msgs.msg import Pose, PoseStamped, Twist, Wrench, WrenchStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Header

from . import core
from .common import ARM_JOINTS, np_to_pose, pose_to_np, set_vec, vec
from .world import OBJECTS


class RobotNode(Node):
    def __init__(self):
        super().__init__('kinova_robot_node')
        p = lambda name, value: self.declare_parameter(name, value).value
        self.gains = dict(kp_lin=p('kp_lin', 3.0), kp_ang=p('kp_ang', 2.0),
                          compliance=p('compliance', 0.002), f_free=p('f_free', 2.0),
                          v_max=p('v_max', 0.20), w_max=p('w_max', 0.7))
        self.timeout = p('target_timeout', 0.4)
        self.f_stop = p('f_stop', 40.0)
        self.z_min = p('z_min', 0.08)

        self.target = None
        self.target_time = 0.0
        self.pose = None
        self.joints = None
        self.samples = []  # muestras del sensor llegadas desde el último ciclo
        self.raw_f = None
        self.filter = core.LowPass()
        p('force_cutoff_hz', 2.0)  # ajustable en marcha con ros2 param set
        self.force = np.zeros(3)
        self.tare_samples = []
        self.mass = None  # masa que cuelga del sensor, se estima al arrancar
        self.gripper = 0.0

        self.tf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.tf, self)
        self.create_subscription(PoseStamped, '/teleop/target', self.on_target, 1)
        self.create_subscription(Float64, '/teleop/gripper', self.on_gripper, 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 1)
        self.create_subscription(Wrench, '/wrist_ft', self.on_wrench, 10)
        self.pub_twist = self.create_publisher(Twist, '/tool_twist_vel', 1)
        self.pub_gripper = self.create_publisher(Float64, '/gripper_cmd', 1)
        self.pub_pose = self.create_publisher(PoseStamped, '/remote/ee_pose', 1)
        self.pub_joints = self.create_publisher(JointState, '/remote/joint_states', 1)
        self.pub_force = self.create_publisher(WrenchStamped, '/remote/ee_force', 1)
        self.pub_echo = self.create_publisher(Header, '/remote/echo', 1)
        for name in OBJECTS:
            pub = self.create_publisher(PoseStamped, f'/remote/objects/{name}', 1)
            self.create_subscription(
                Pose, f'/model/{name}/pose',
                lambda m, pub=pub: pub.publish(
                    PoseStamped(header=Header(frame_id='base_link'), pose=m)), 1)

        # Reloj de pared: el lazo y los timeouts no dependen de /clock
        self.create_timer(0.01, self.control)
        self.create_timer(0.02, self.telemetry)

    def on_target(self, msg):
        self.target = pose_to_np(msg.pose)
        self.target_time = time.monotonic()
        self.pub_echo.publish(msg.header)  # el operador mide con ello el tiempo de ida y vuelta

    def on_gripper(self, msg):
        self.gripper = float(np.clip(msg.data, 0.0, 1.0))

    def on_joints(self, msg):
        self.joints = msg

    def on_wrench(self, msg):
        self.samples.append(vec(msg.force))

    def update_state(self):
        try:
            t = self.tf.lookup_transform('base_link', 'end_effector_link', rclpy.time.Time())
            s = self.tf.lookup_transform('base_link', 'bracelet_link', rclpy.time.Time())
        except tf2_ros.TransformException:
            return False
        tr, r = t.transform.translation, t.transform.rotation
        self.pose = (np.array([tr.x, tr.y, tr.z]), np.array([r.x, r.y, r.z, r.w]))
        if self.samples:  # la mediana de las muestras nuevas descarta los picos aislados
            self.raw_f = np.median(self.samples, axis=0)
            self.samples = []
        if self.raw_f is None:
            return False
        r = s.transform.rotation
        f_base = core.q_to_matrix([r.x, r.y, r.z, r.w]) @ self.raw_f
        if self.mass is None:
            self.tare_samples.append(np.linalg.norm(self.raw_f))
            if len(self.tare_samples) >= 100:
                self.mass = float(np.median(self.tare_samples)) / core.G
                self.get_logger().info(f'Tara del sensor: {self.mass:.3f} kg. Listo.')
            return False
        # compensación de gravedad: fuerza del entorno = medida - peso (peso = [0,0,-mg])
        external = f_base + np.array([0.0, 0.0, self.mass * core.G])
        self.gains['compliance'] = float(self.get_parameter('compliance').value)
        cutoff = max(0.2, float(self.get_parameter('force_cutoff_hz').value))
        self.force = self.filter.update(external, cutoff, 0.01)  # ciclo de 100 Hz
        return True

    def control(self):
        if not self.update_state():
            return
        twist = Twist()
        fresh = time.monotonic() - self.target_time < self.timeout
        if self.target is not None and fresh:
            p_t = self.target[0].copy()
            p_t[2] = max(p_t[2], self.z_min)
            v, w = core.pose_servo(*self.pose, p_t, core.q_norm(self.target[1]),
                                   self.force, **self.gains)
            f = np.linalg.norm(self.force)
            # límite de fuerza progresivo: entre 0.7 f_stop y f_stop se va anulando el avance
            # contra el contacto (retirarse siempre está permitido)
            k = float(np.clip((f / self.f_stop - 0.7) / 0.3, 0.0, 1.0))
            if k > 0:
                n = self.force / f
                v = v - k * min(0.0, float(v @ n)) * n + 0.02 * k * n  # y retroceso suave
                w = (1.0 - k) * w
            set_vec(twist.linear, v)
            set_vec(twist.angular, w)
        # sin consigna reciente se publica cero: el robot se queda quieto
        self.pub_twist.publish(twist)
        self.pub_gripper.publish(Float64(data=self.gripper))

    def telemetry(self):
        if self.pose is None or self.joints is None or self.mass is None:
            return
        stamp = self.get_clock().now().to_msg()
        self.pub_pose.publish(np_to_pose(*self.pose, stamp))
        if all(j in self.joints.name for j in ARM_JOINTS):
            self.joints.header.stamp = stamp  # hora real (no la de simulación) para el operador
            self.pub_joints.publish(self.joints)
        w = WrenchStamped()
        w.header.stamp, w.header.frame_id = stamp, 'base_link'
        set_vec(w.wrench.force, self.force)
        self.pub_force.publish(w)


def main():
    rclpy.init()
    node = RobotNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.pub_twist.publish(Twist())
            node.destroy_node()
            rclpy.shutdown()
