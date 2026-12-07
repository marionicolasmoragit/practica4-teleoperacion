"""Lado LOCAL (operador): lee el Omni, genera consignas y devuelve la fuerza."""
import json
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseStamped, WrenchStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState, Joy
from std_msgs.msg import ColorRGBA, Float64, Header, String
from visualization_msgs.msg import Marker, MarkerArray

from . import core
from .common import np_to_pose, pose_to_np, set_vec, vec
from .world import OBJECTS


class OperatorNode(Node):
    def __init__(self):
        super().__init__('omni_operator_node')
        p = lambda name, value: self.declare_parameter(name, value).value
        axes = p('axis_matrix', [0.0, 0.0, -1.0, -1.0, 0.0, 0.0, 0.0, 1.0, 0.0])
        self.mapper = core.ClutchMapper(axes, p('scale', 2.5), p('rot_scale', 1.0),
                                        p('pen_axis', [0.0, 0.0, 0.0]))
        self.haptic = core.HapticRenderer(axes, gain=p('force_gain', 0.08),
                                          weight_gain=p('weight_gain', 1.0),
                                          f_max=p('force_max', 2.5))
        self.leash = p('leash', 0.12)
        self.z_min = p('z_min', 0.08)
        self.r_max = p('r_max', 0.85)
        self.compensate = p('compensate_delay', True)
        omni = p('omni_ns', '/arm')

        self.omni = None          # (p, q)
        self.omni_time = 0.0
        self.omni_vel = np.zeros(3)
        self.clutch = False
        self.back_pressed = False
        self.target = None        # consigna enviada al robot (p, q)
        self.home = None
        self.homing = False
        self.robot = None
        self.robot_time = 0.0
        self.force = np.zeros(3)
        self.force_time = 0.0
        self.rtt = 0.0
        self.gripper = 0.0
        self.objects = {n: (np.array(o[2]), np.array([0, 0, 0, 1.0])) for n, o in OBJECTS.items()}
        self.last_tick = time.monotonic()
        self.omni_topic = omni + '/measured_cp'
        self.duplicated = False  # más de un driver publicando la pose del Omni
        # El Touch (LAN) se calibra con el lápiz en el tintero: hasta entonces la posición
        # es errónea y no hay fuerza. None = el driver no informa (no se bloquea).
        self.homed = None
        try:
            from crtk_msgs.msg import OperatingState
            self.create_subscription(OperatingState, omni + '/operating_state',
                                     self.on_operating_state, 10)
        except ImportError:
            self.get_logger().warn('crtk_msgs no disponible: no se comprueba la calibración')

        self.create_subscription(PoseStamped, omni + '/measured_cp', self.on_omni, 1)
        self.create_subscription(Joy, omni + '/front', self.on_front, 10)
        self.create_subscription(Joy, omni + '/back', self.on_back, 10)
        self.create_subscription(PoseStamped, '/op/ee_pose', self.on_robot, 1)
        self.create_subscription(WrenchStamped, '/op/ee_force', self.on_force, 1)
        self.create_subscription(Header, '/op/echo', self.on_echo, 1)
        self.create_subscription(String, '/op/command', self.on_command, 10)
        for n in OBJECTS:
            self.create_subscription(
                PoseStamped, f'/op/objects/{n}',
                lambda m, n=n: self.objects.__setitem__(n, pose_to_np(m.pose)), 1)
        self.pub_force = self.create_publisher(WrenchStamped, omni + '/servo_cf', 1)
        self.pub_target = self.create_publisher(PoseStamped, '/op/target', 1)
        self.pub_gripper = self.create_publisher(Float64, '/op/gripper', 1)
        self.pub_status = self.create_publisher(String, '/op/status', 1)
        self.pub_markers = self.create_publisher(MarkerArray, '/op/markers', 1)

        self.create_timer(0.002, self.haptic_loop)   # 500 Hz
        self.create_timer(0.01, self.command_loop)   # 100 Hz
        self.create_timer(0.05, self.display_loop)   # 20 Hz
        self.create_timer(1.0, self.check_drivers)

    def on_operating_state(self, msg):
        homed = bool(msg.is_homed)
        if homed != self.homed:
            self.mapper.release()  # al calibrarse la posición salta: re-anclar
            if homed:
                self.get_logger().info('Omni calibrado.')
            else:
                self.get_logger().warn('Omni sin calibrar: pon el lápiz en el tintero.')
        self.homed = homed

    def ready(self):
        return not self.duplicated and self.homed is not False

    def check_drivers(self):
        self.duplicated = self.count_publishers(self.omni_topic) > 1
        if self.duplicated:
            self.get_logger().error(
                f'Hay varios drivers publicando {self.omni_topic}: teleoperación bloqueada. '
                'Cierra el que sobra y reinicia este launch.', throttle_duration_sec=5.0)

    # ---------------------------------------------------------- entradas
    def on_omni(self, msg):
        now = time.monotonic()
        pose = pose_to_np(msg.pose)
        if self.omni is not None:
            dt = now - self.omni_time
            if 0.0002 < dt < 0.1:
                v = (pose[0] - self.omni[0]) / dt
                self.omni_vel += dt / (0.02 + dt) * (v - self.omni_vel)
        self.omni, self.omni_time = pose, now

    def on_front(self, msg):
        if msg.buttons:
            self.clutch = msg.buttons[0] == 1
            if self.clutch:
                self.homing = False
            else:
                self.mapper.release()

    def on_back(self, msg):
        if msg.buttons:
            pressed = msg.buttons[0] == 1
            if pressed and not self.back_pressed:
                self.gripper = 0.0 if self.gripper > 0.5 else 1.0
            self.back_pressed = pressed

    def on_robot(self, msg):
        self.robot, self.robot_time = pose_to_np(msg.pose), time.monotonic()
        if self.target is None:
            self.target = self.home = (self.robot[0].copy(), self.robot[1].copy())

    def on_force(self, msg):
        self.force, self.force_time = vec(msg.wrench.force), time.monotonic()

    def on_echo(self, msg):
        sent = msg.stamp.sec + msg.stamp.nanosec * 1e-9
        rtt = self.get_clock().now().nanoseconds * 1e-9 - sent
        self.rtt += 0.05 * (rtt - self.rtt)

    def on_command(self, msg):
        """Órdenes de la interfaz en JSON: {"scale": 2.0, "home": true, ...}"""
        c = json.loads(msg.data)
        if 'scale' in c:
            self.mapper.scale = float(c['scale'])
        if 'force_gain' in c:
            self.haptic.gain = float(c['force_gain'])
        if 'weight_gain' in c:
            self.haptic.weight_gain = float(c['weight_gain'])
        if 'compensate' in c:
            self.compensate = bool(c['compensate'])
            self.haptic.energy = 0.0
        if 'gripper' in c:
            self.gripper = float(c['gripper'])
        if c.get('home') and not self.clutch:
            self.homing = True

    def alive(self, stamp, limit):
        return time.monotonic() - stamp < limit

    # ---------------------------------------------------------- bucles
    def command_loop(self):
        if self.target is None:
            return
        link_ok = self.alive(self.robot_time, 1.5)
        if not link_ok:
            self.mapper.release()
            self.homing = False
            self.target = (self.robot[0].copy(), self.robot[1].copy())
        elif self.clutch and self.ready() and self.omni is not None and self.alive(self.omni_time, 0.1):
            p, q = self.mapper.update(*self.omni, *self.target)
            # con retardo la medida llega tarde: se amplía la correa para no frenar al operador
            leash = self.leash + 0.2 * self.rtt
            clipped = core.limit_target(p, self.robot[0], leash, self.z_min, self.r_max)
            if np.linalg.norm(clipped - p) > 1e-6:  # en un límite: arrastrar el ancla
                a = self.mapper.anchor
                if a is not None:
                    self.mapper.anchor = (a[0], a[1], a[2] + clipped - p, a[3], a[4])
            self.target = (clipped, q)
        else:
            self.mapper.release()
            if self.homing:
                d = self.home[0] - self.target[0]
                rot = core.q_to_rotvec(core.q_mul(self.home[1], core.q_conj(self.target[1])))
                step_q = core.rotvec_to_q(core.clip_norm(rot, 0.004))
                self.target = (self.target[0] + core.clip_norm(d, 0.001),
                               core.q_norm(core.q_mul(step_q, self.target[1])))
                self.homing = np.linalg.norm(d) > 1e-3 or np.linalg.norm(rot) > 1e-2
        stamp = self.get_clock().now().to_msg()
        self.pub_target.publish(np_to_pose(*self.target, stamp))
        self.pub_gripper.publish(Float64(data=self.gripper))

    def haptic_loop(self):
        now = time.monotonic()
        dt = min(max(now - self.last_tick, 1e-4), 0.02)
        self.last_tick = now
        active = (self.clutch and self.ready() and self.alive(self.omni_time, 0.1)
                  and self.alive(self.force_time, 1.0))
        if active:
            f = self.haptic.update(self.force, self.omni_vel, dt, self.rtt, self.compensate,
                                   holding=self.gripper > 0.5)
        else:  # sin botón (nadie sujeta el lápiz con seguridad) o sin datos: fuerza nula
            self.haptic.reset()
            f = self.haptic.out
        msg = WrenchStamped()
        msg.header.stamp, msg.header.frame_id = self.get_clock().now().to_msg(), 'base'
        set_vec(msg.wrench.force, f)
        self.pub_force.publish(msg)

    def display_loop(self):
        as_list = lambda a: None if a is None else [round(float(x), 4) for x in a]
        pose = lambda t: None if t is None else as_list(np.r_[t[0], t[1]])
        self.pub_status.publish(String(data=json.dumps(dict(
            omni=pose(self.omni), target=pose(self.target), robot=pose(self.robot),
            force=as_list(self.force), omni_force=as_list(self.haptic.out),
            clutch=self.clutch, gripper=self.gripper, rtt=self.rtt,
            passivity=self.haptic.alpha, scale=self.mapper.scale,
            omni_dup=self.duplicated, omni_homed=self.homed, omni_ok=self.alive(self.omni_time, 0.5), link_ok=self.alive(self.robot_time, 1.0),
            objects={n: pose(o) for n, o in self.objects.items()}))))
        self.publish_markers()

    def publish_markers(self):
        arr = MarkerArray()

        def marker(ident, kind, scale, rgba, pose=None, text=''):
            m = Marker(ns='teleop', id=ident, type=kind, action=Marker.ADD, text=text)
            m.header.frame_id = 'op/world'
            if pose is not None:
                m.pose = np_to_pose(*pose, m.header.stamp).pose
            m.scale.x, m.scale.y, m.scale.z = map(float, scale)
            m.color = ColorRGBA(r=float(rgba[0]), g=float(rgba[1]), b=float(rgba[2]),
                                a=float(rgba[3]))
            arr.markers.append(m)
            return m

        for i, (n, (shape, size, _, color, _m)) in enumerate(OBJECTS.items()):
            kind = Marker.CUBE if shape == 'box' else Marker.SPHERE
            marker(i, kind, size, (*color, 0.9), self.objects[n])
        if self.target is not None:  # "fantasma": adónde se ha ordenado ir (sin retardo)
            marker(20, Marker.SPHERE, (0.04, 0.04, 0.04), (1, 0.9, 0, 0.7), self.target)
        if self.robot is not None:
            a = marker(21, Marker.ARROW, (0.012, 0.025, 0.03), (1, 0, 1, 1))
            start, end = self.robot[0], self.robot[0] + 0.01 * self.force
            a.points = [Point(x=float(v[0]), y=float(v[1]), z=float(v[2])) for v in (start, end)]
            text = (np.array([0.0, 0.0, 1.1]), np.array([0, 0, 0, 1.0]))
            marker(22, Marker.TEXT_VIEW_FACING, (0, 0, 0.05), (1, 1, 1, 1), text,
                   f'F = {np.linalg.norm(self.force):.1f} N   RTT = {1000 * self.rtt:.0f} ms')
        self.pub_markers.publish(arr)


def main():
    rclpy.init()
    node = OperatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            for _ in range(10):  # dejar el Omni sin fuerza
                node.pub_force.publish(WrenchStamped())
                time.sleep(0.005)
            node.destroy_node()
            rclpy.shutdown()
