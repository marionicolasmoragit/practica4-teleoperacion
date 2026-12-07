"""Lógica sin ROS: cuaterniones, control de pose, fuerza háptica y retardo."""
import heapq
import math
import random

import numpy as np

G = 9.81


# ---------------------------------------------------------------- cuaterniones [x, y, z, w]
def q_norm(q):
    q = np.asarray(q, dtype=float)
    n = np.linalg.norm(q)
    return q / n if n > 1e-9 else np.array([0.0, 0.0, 0.0, 1.0])


def q_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array([
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz])


def q_conj(q):
    return np.array([-q[0], -q[1], -q[2], q[3]])


def q_to_rotvec(q):
    """Vector eje*ángulo (camino corto)."""
    q = q_norm(q)
    if q[3] < 0:
        q = -q
    s = np.linalg.norm(q[:3])
    if s < 1e-9:
        return np.zeros(3)
    return q[:3] / s * 2.0 * math.atan2(s, q[3])


def rotvec_to_q(r):
    a = np.linalg.norm(r)
    if a < 1e-9:
        return np.array([0.0, 0.0, 0.0, 1.0])
    return np.r_[np.asarray(r) / a * math.sin(a / 2), math.cos(a / 2)]


def q_to_matrix(q):
    x, y, z, w = q_norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def rotation_between(a, b):
    """Rotación mínima (matriz) que lleva la dirección a a la dirección b."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    a, b = a / np.linalg.norm(a), b / np.linalg.norm(b)
    axis, c = np.cross(a, b), float(a @ b)
    if np.linalg.norm(axis) < 1e-9:
        if c > 0:
            return np.eye(3)
        perp = np.cross(a, [1.0, 0, 0] if abs(a[0]) < 0.9 else [0, 1.0, 0])
        return q_to_matrix(rotvec_to_q(math.pi * perp / np.linalg.norm(perp)))
    angle = math.atan2(np.linalg.norm(axis), c)
    return q_to_matrix(rotvec_to_q(axis / np.linalg.norm(axis) * angle))


def clip_norm(v, limit):
    n = np.linalg.norm(v)
    return v * (limit / n) if n > limit else v


def deadband(v, width):
    """Zona muerta continua sobre el módulo (sin escalón al salir de ella)."""
    n = np.linalg.norm(v)
    return v * ((n - width) / n) if n > width else np.zeros(3)


# ---------------------------------------------------------------- filtrado
class LowPass:
    """Paso bajo de 2º orden (dos etapas de 1er orden en cascada, sin sobreoscilación)."""

    def __init__(self):
        self.s1 = self.s2 = np.zeros(3)

    def update(self, x, cutoff_hz, dt):
        # cada etapa se corta más arriba para que el conjunto caiga 3 dB en cutoff_hz
        tau = math.sqrt(math.sqrt(2.0) - 1.0) / (2.0 * math.pi * cutoff_hz)
        a = dt / (tau + dt)
        self.s1 = self.s1 + a * (x - self.s1)
        self.s2 = self.s2 + a * (self.s1 - self.s2)
        return self.s2


# ---------------------------------------------------------------- mapeo maestro -> esclavo
class ClutchMapper:
    """El extremo del robot replica el movimiento del lápiz mientras se pulsa el botón.

    Al pulsar se guarda un ancla (pose del Omni y consigna del robot). Desde ahí:
        p = p_r0 + escala * M (p_o - p_o0)
        q = rot(A M rotvec(q_o q_o0*)) q_r0
    M es la matriz que lleva ejes del Omni a ejes de la base del robot.
    A alinea, en el ancla, la dirección del lápiz con la de la pinza (eje z de la
    herramienta): así el giro se copia respecto al lápiz. Barrer el lápiz con la
    horquilla barre la pinza; girarlo sobre sí mismo gira la pinza sobre sí misma.
    pen_axis = dirección de la punta en ejes locales del lápiz (de calibrate_omni);
    a cero se copia el giro en ejes del mundo, sin alinear.
    """

    def __init__(self, axis_matrix, scale=2.5, rot_scale=1.0, pen_axis=(0.0, 0.0, 0.0)):
        self.M = np.asarray(axis_matrix, dtype=float).reshape(3, 3)
        self.scale = scale
        self.rot_scale = rot_scale
        self.pen_axis = np.asarray(pen_axis, dtype=float)
        self.align = np.eye(3)
        self.anchor = None

    def release(self):
        self.anchor = None

    def update(self, omni_p, omni_q, target_p, target_q):
        """Devuelve la nueva consigna (p, q). target_* es la consigna vigente."""
        if self.anchor is None:
            self.anchor = (omni_p.copy(), q_norm(omni_q),
                           target_p.copy(), q_norm(target_q), self.scale)
            self.align = np.eye(3)
            if np.linalg.norm(self.pen_axis) > 0.5:
                pen = self.M @ q_to_matrix(omni_q) @ self.pen_axis   # punta, ejes del robot
                tool = q_to_matrix(target_q)[:, 2]                    # avance de la pinza
                self.align = rotation_between(pen, tool)
        o_p, o_q, r_p, r_q, s = self.anchor
        if s != self.scale:  # cambio de escala en marcha: re-anclar sin saltos
            self.anchor = None
            return target_p, target_q
        p = r_p + s * self.M @ (omni_p - o_p)
        dr = q_to_rotvec(q_mul(q_norm(omni_q), q_conj(o_q)))
        q = q_norm(q_mul(rotvec_to_q(self.rot_scale * self.align @ self.M @ dr), r_q))
        return p, q


def limit_target(p, measured_p, leash, z_min, r_max):
    """Recorta la consigna al espacio de trabajo y a una distancia máxima del robot."""
    if measured_p is not None:
        p = measured_p + clip_norm(p - measured_p, leash)
    p = np.array(p, dtype=float)
    p[2] = max(p[2], z_min)
    shoulder = np.array([0.0, 0.0, 0.28])
    return shoulder + clip_norm(p - shoulder, r_max)


# ---------------------------------------------------------------- lazo en el lado robot
def pose_servo(p, q, p_t, q_t, force, kp_lin, kp_ang, compliance, f_free, v_max, w_max):
    """Twist (base) = P sobre el error de pose + admitancia con la fuerza de contacto."""
    v = kp_lin * (p_t - p) + compliance * deadband(force, f_free)
    w = kp_ang * q_to_rotvec(q_mul(q_t, q_conj(q)))
    return clip_norm(v, v_max), clip_norm(w, w_max)


# ---------------------------------------------------------------- háptica
class HapticRenderer:
    """Fuerza del robot (base) -> fuerza segura para el Omni (ejes del Omni).

    Con compensación de retardo se añade:
      * ganancia reducida y amortiguamiento proporcional al retardo,
      * observador/controlador de pasividad (TDPA) que disipa la energía que
        el canal retardado haya generado de más.

    Peso: con la pinza cerrada, la fuerza vertical hacia abajo es el peso del objeto
    cogido. Va por un canal propio, sin zona muerta y con más ganancia (weight_gain),
    porque un cubo de 0.1 kg (~1 N) se perdería en el canal de contacto.
    """

    def __init__(self, axis_matrix, gain=0.08, f_dead=1.0, f_max=2.5, tau=0.03,
                 slew=25.0, damp_per_s=8.0, weight_gain=1.0, weight_max=1.5):
        self.M = np.asarray(axis_matrix, dtype=float).reshape(3, 3)
        self.gain, self.f_dead, self.f_max = gain, f_dead, f_max
        self.weight_gain, self.weight_max = weight_gain, weight_max
        self.tau, self.slew = tau, slew
        self.damp_per_s = damp_per_s
        self.reset()

    def reset(self):
        self.filtered = np.zeros(3)
        self.out = np.zeros(3)
        self.energy = 0.0  # energía absorbida por el dispositivo [J]
        self.alpha = 0.0

    def update(self, robot_force, omni_vel, dt, delay=0.0, compensate=True, holding=False):
        gain, damping, scale = self.gain, 0.0, 1.0
        if compensate:
            scale = 1.0 / (1.0 + 2.0 * delay)
            damping = self.damp_per_s * delay
        force = np.array(robot_force, dtype=float)
        weight = np.zeros(3)
        if holding and force[2] < 0.0:  # el peso sale del canal de contacto
            weight[2] = max(self.weight_gain * force[2], -self.weight_max)
            force[2] = 0.0
        desired = scale * (gain * self.M.T @ deadband(force, self.f_dead) + self.M.T @ weight)
        self.filtered += dt / (self.tau + dt) * (desired - self.filtered)
        f = self.filtered - damping * omni_vel
        self.alpha = 0.0  # fracción de fuerza "activa" retirada por pasividad (0..1)
        if compensate:
            work = float(f @ omni_vel) * dt  # energía que se entregaría a la mano
            v2 = float(omni_vel @ omni_vel)
            if work > self.energy and v2 > 1e-4:
                self.alpha = min(1.0, (work - self.energy) / work) if work > 0 else 0.0
                f = f - self.alpha * (float(f @ omni_vel) / v2) * omni_vel
        f = clip_norm(f, self.f_max)
        self.out = self.out + clip_norm(f - self.out, self.slew * dt)
        if compensate:
            self.energy = min(self.energy - float(self.out @ omni_vel) * dt, 0.05)
        return self.out


# ---------------------------------------------------------------- canal con retardo
class DelayLine:
    """Cola FIFO con retardo, jitter y pérdidas. Nunca reordena mensajes."""

    def __init__(self, rng=None):
        self.queue, self.count, self.last_due = [], 0, 0.0
        self.rng = rng or random.Random()

    def push(self, item, now, delay, jitter=0.0, loss=0.0):
        if loss > 0 and self.rng.random() < loss:
            return
        due = now + max(0.0, delay + self.rng.uniform(-jitter, jitter))
        self.last_due = due = max(due, self.last_due)
        heapq.heappush(self.queue, (due, self.count, item))
        self.count += 1

    def pop_ready(self, now):
        ready = []
        while self.queue and self.queue[0][0] <= now:
            ready.append(heapq.heappop(self.queue)[2])
        return ready
