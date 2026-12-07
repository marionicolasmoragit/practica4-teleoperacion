"""Calibra los ejes del Omni (delante / izquierda / arriba) y hacia dónde apunta el lápiz.

Cada paso se comprueba al soltar el botón: el movimiento debe seguir claramente un eje
del Omni (menos de 30 grados de desviación) y no repetir uno ya usado; si no, se repite.
El resultado se redondea a ejes exactos, así que unos grados de error no afectan.
"""
import os

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Joy

from .core import q_conj, q_mul, q_norm, q_to_rotvec

DEFAULT_OUT = ('/alumno/Phantom/Practica4/omni_axes.yaml' if os.path.isdir('/alumno/Phantom/Practica4')
               else os.path.expanduser('~/omni_axes.yaml'))
STEPS = ['DELANTE (alejándolo de ti)', 'a la IZQUIERDA', 'hacia ARRIBA']
NAMES = 'XYZ'
MAX_ANGLE = 30.0


def snap(v):
    """Eje con signo más cercano a v: (índice, signo, desviación en grados)."""
    u = np.asarray(v, float) / np.linalg.norm(v)
    i = int(np.argmax(np.abs(u)))
    return i, float(np.sign(u[i])), float(np.degrees(np.arccos(min(1.0, abs(u[i])))))


def solve(displacements):
    """Matriz Omni -> robot con ejes exactos. Filas = delante, izquierda, arriba."""
    M = np.zeros((3, 3))
    worst = 0.0
    for row, d in enumerate(displacements):
        i, s, ang = snap(d)
        M[row, i] = s
        worst = max(worst, ang)
    if sorted(np.nonzero(M)[1]) != [0, 1, 2]:
        raise ValueError('Dos movimientos usaron el mismo eje del Omni')
    if np.linalg.det(M) < 0:
        raise ValueError('Uno de los movimientos se hizo en sentido contrario')
    return M, worst


def main():
    rclpy.init()
    node = rclpy.create_node('calibrate_omni')
    ns = node.declare_parameter('omni_ns', '/arm').value
    out = node.declare_parameter('output', DEFAULT_OUT).value
    pose, start, moves, twist = [None], [None], [], []
    homed = [None]

    try:
        from crtk_msgs.msg import OperatingState
        node.create_subscription(OperatingState, ns + '/operating_state',
                                 lambda m: homed.__setitem__(0, bool(m.is_homed)), 10)
    except ImportError:
        pass

    def prompt():
        if len(moves) < 3:
            print(f'\n[{len(moves) + 1}/4] Mantén el botón delantero, mueve el lápiz unos 8 cm '
                  f'{STEPS[len(moves)]} en línea recta (sin girarlo) y suelta.', flush=True)
        else:
            print('\n[4/4] Mantén el botón delantero y GIRA EL LÁPIZ SOBRE SÍ MISMO unos 90°,'
                  ' como si apretaras un tornillo con la punta (horario mirando hacia la punta).'
                  ' No lo desplaces, y suelta.', flush=True)

    def on_pose(m):
        p, o = m.pose.position, m.pose.orientation
        pose[0] = (np.array([p.x, p.y, p.z]), q_norm([o.x, o.y, o.z, o.w]))

    def on_button(m):
        if not m.buttons or pose[0] is None or twist:
            return
        if m.buttons[0] == 1:
            if homed[0] is False:
                print('  El Omni no está calibrado: mete el lápiz en el tintero, espera y repite.')
                return
            start[0] = pose[0]
            return
        if m.buttons[0] != 0 or start[0] is None:
            return
        (p0, q0), (p1, q1), start[0] = start[0], pose[0], None
        if len(moves) < 3:
            d = p1 - p0
            if np.linalg.norm(d) < 0.03:
                print(f'  Movimiento corto ({100 * np.linalg.norm(d):.1f} cm), repite.')
            else:
                i, s, ang = snap(d)
                used = [snap(x)[0] for x in moves]
                axis = f'{"+" if s > 0 else "-"}{NAMES[i]}'
                if ang > MAX_ANGLE:
                    print(f'  Demasiado torcido ({ang:.0f}° respecto al eje {axis}), repite más recto.')
                elif i in used:
                    print(f'  Ese movimiento sigue el eje {axis}, ya usado en otro paso. '
                          '¿Te has equivocado de dirección? Repite.')
                else:
                    moves.append(d)
                    print(f'  OK: eje {axis} del Omni (desviación {ang:.0f}°).')
                    if len(moves) == 3:
                        try:
                            solve(moves)
                        except ValueError as e:
                            print(f'\n  {e}. Empezamos de nuevo.')
                            moves.clear()
        else:
            r = q_to_rotvec(q_mul(q_conj(q0), q1))  # giro en ejes locales del lápiz
            i, s, ang = snap(r) if np.linalg.norm(r) > 1e-6 else (0, 1.0, 90.0)
            if np.linalg.norm(r) < 0.6:
                print(f'  Giro corto ({np.degrees(np.linalg.norm(r)):.0f}°, mínimo 35°), repite.')
            elif ang > MAX_ANGLE:
                print(f'  El giro no fue sobre el eje del lápiz ({ang:.0f}° de desviación), repite.')
            else:
                v = np.zeros(3)
                v[i] = s
                twist.append(v)
                print(f'  OK: la punta apunta al eje {"+" if s > 0 else "-"}{NAMES[i]} local del lápiz.')
        if not twist:
            prompt()

    node.create_subscription(PoseStamped, ns + '/measured_cp', on_pose, 1)
    node.create_subscription(Joy, ns + '/front', on_button, 10)
    print('Calibración de ejes. Coloca el Omni de frente a ti, como lo vas a usar.')
    if node.count_publishers(ns + '/measured_cp') == 0:
        print(f'Esperando al driver del Omni ({ns}/measured_cp)...')
    prompt()
    while rclpy.ok() and not twist:
        rclpy.spin_once(node, timeout_sec=0.1)
    if twist:
        M, worst = solve(moves)
        flat = ', '.join(f'{v:.1f}' for v in M.ravel())
        pen = ', '.join(f'{v:.1f}' for v in twist[0])
        with open(out, 'w') as f:
            f.write(f'omni_operator_node:\n  ros__parameters:\n    axis_matrix: [{flat}]\n'
                    f'    pen_axis: [{pen}]\n')
        print(f'\nGuardado en {out}\n  axis_matrix: [{flat}]\n  pen_axis: [{pen}]'
              f'\nReinicia operator.launch.py para usarlo.')
