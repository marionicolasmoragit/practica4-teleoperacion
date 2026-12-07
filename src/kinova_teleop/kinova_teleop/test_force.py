"""Prueba del Omni: empuja el lápiz con una fuerza conocida (solo con el driver en marcha)."""
import time

import rclpy
from geometry_msgs.msg import WrenchStamped


def main():
    rclpy.init()
    node = rclpy.create_node('test_force')
    ns = node.declare_parameter('omni_ns', '/arm').value
    pub = node.create_publisher(WrenchStamped, ns + '/servo_cf', 1)
    time.sleep(1.0)
    others = node.count_publishers(ns + '/servo_cf') - 1
    if others:
        print(f'AVISO: hay {others} nodo(s) más publicando fuerza (cierra operator.launch.py).')
    print(f'Suscriptores de {ns}/servo_cf: {node.count_subscribers(ns + "/servo_cf")} (debe ser 1, el driver)')
    try:
        for axis in 'xyz':
            print(f'Sujeta el lápiz: 1.5 N en el eje {axis} del Omni durante 3 s...')
            t0 = time.time()
            while time.time() - t0 < 3.0:
                m = WrenchStamped()
                m.header.stamp = node.get_clock().now().to_msg()
                m.header.frame_id = 'base'
                setattr(m.wrench.force, axis, 1.5)
                pub.publish(m)
                time.sleep(0.002)
            for _ in range(50):
                pub.publish(WrenchStamped())
                time.sleep(0.002)
            time.sleep(1.0)
    finally:
        for _ in range(50):
            pub.publish(WrenchStamped())
            time.sleep(0.002)
        print('Fin. Si no has notado nada, el problema está en el driver o el dispositivo.')
