import numpy as np

from kinova_teleop import core
from kinova_teleop.calibrate_omni import solve

M = [0, 0, -1, -1, 0, 0, 0, 1, 0]
Q = np.array([0, 0, 0, 1.0])


def test_clutch_replica_movimiento_sin_saltos():
    m = core.ClutchMapper(M, scale=2.0)
    p0, o0 = np.array([0.5, 0, 0.4]), np.array([0.01, 0.02, 0.03])
    p, q = m.update(o0, Q, p0, Q)
    assert np.allclose(p, p0) and np.allclose(q, Q)
    p, _ = m.update(o0 + [0, 0, -0.05], Q, p, q)  # delante en el Omni
    assert np.allclose(p, p0 + [0.1, 0, 0])
    m.release()  # recolocar el lápiz no mueve el robot
    p2, _ = m.update(np.zeros(3), Q, p, Q)
    assert np.allclose(p2, p)


def test_rotacion_se_expresa_en_ejes_del_robot():
    m = core.ClutchMapper(M)
    m.update(np.zeros(3), Q, np.zeros(3), Q)
    _, q = m.update(np.zeros(3), core.rotvec_to_q([0, 0.3, 0]), np.zeros(3), Q)
    assert np.allclose(core.q_to_rotvec(q), [0, 0, 0.3])  # girar sobre la vertical


def test_servo_va_hacia_la_consigna_y_cede_ante_la_fuerza():
    g = dict(kp_lin=3, kp_ang=2, compliance=0.006, f_free=2, v_max=0.2, w_max=0.7)
    v, w = core.pose_servo(np.zeros(3), Q, np.array([0.02, 0, 0]), Q, np.zeros(3), **g)
    assert np.allclose(v, [0.06, 0, 0]) and np.allclose(w, 0)
    v, _ = core.pose_servo(np.zeros(3), Q, np.array([0, 0, -0.02]), Q, np.array([0, 0, 20.]), **g)
    assert v[2] > 0


def test_fuerza_mismo_sentido_saturada():
    h = core.HapticRenderer(M, gain=0.1)
    for _ in range(500):
        f = h.update([0, 0, 1000], np.zeros(3), 0.002)
    assert np.isclose(f[1], 2.5) and np.allclose(f[[0, 2]], 0)


def test_pasividad_limita_la_energia_generada():
    def injected(compensate):
        h, total = core.HapticRenderer(M, gain=0.1), 0.0
        for _ in range(2000):  # el canal empuja siempre a favor del movimiento
            v = np.array([0, 0.05, 0])
            f = h.update([0, 0, 20], v, 0.002, delay=0.0, compensate=compensate)
            total += float(f @ v) * 0.002
        return total
    assert injected(True) < 0.3 * injected(False)


def test_retardo_conserva_el_orden():
    d = core.DelayLine()
    for i in range(50):
        d.push(i, i * 0.01, 0.2, jitter=0.1)
    assert d.pop_ready(0.05) == []
    assert d.pop_ready(10) == list(range(50))


def test_calibracion():
    R = np.array(M, float).reshape(3, 3)
    found, _ = solve([0.08 * R[i] for i in range(3)])
    assert np.allclose(found, R)
    noisy, worst = solve([0.08 * R[i] + [0.01, 0.015, -0.01] for i in range(3)])
    assert np.allclose(noisy, R) and worst > 5
    import pytest
    with pytest.raises(ValueError):  # izquierda hecha al revés
        solve([0.08 * R[0], -0.08 * R[1], 0.08 * R[2]])


def test_paso_bajo_atenua_ruido_y_conserva_la_media():
    f, rng = core.LowPass(), np.random.default_rng(0)
    out = np.array([f.update(np.array([0, 0, 20.]) + rng.normal(0, 10, 3), 2.0, 0.01)
                    for _ in range(3000)])[200:]
    assert np.allclose(out.mean(0), [0, 0, 20], atol=0.5)
    assert out.std(0).max() < 2.5


def test_giro_respecto_al_lapiz():
    """Con el lápiz apuntando hacia el operador y la pinza hacia delante, barrer el lápiz
    a la izquierda debe barrer la pinza a la izquierda, no hacerla rodar."""
    m = core.ClutchMapper(np.eye(3), pen_axis=[1.0, 0, 0])  # punta = x local del lápiz
    pen0 = core.rotvec_to_q([0, 0, np.pi])             # lápiz apuntando a -x
    tool0 = core.rotvec_to_q([0, np.pi / 2, 0])        # pinza (z) apuntando a +x
    m.update(np.zeros(3), pen0, np.zeros(3), tool0)
    turn = core.rotvec_to_q([0, 0, 0.3])               # giro de 0.3 rad sobre la vertical
    _, q = m.update(np.zeros(3), core.q_mul(turn, pen0), np.zeros(3), tool0)
    before = core.q_to_matrix(pen0) @ [1, 0, 0]
    after = core.q_to_matrix(core.q_mul(turn, pen0)) @ [1, 0, 0]
    # la pinza se desvía el mismo ángulo, y hacia el mismo lado respecto a su dirección
    tool_after = core.q_to_matrix(q)[:, 2]
    assert np.isclose(np.degrees(np.arccos(tool_after @ [1, 0, 0])), np.degrees(0.3), atol=0.5)
    assert np.sign(np.cross(before, after)[2]) == np.sign(np.cross([1, 0, 0], tool_after)[2])
    # girar el lápiz sobre su eje gira la pinza sobre el suyo
    m.release()
    m.update(np.zeros(3), pen0, np.zeros(3), tool0)
    roll = core.rotvec_to_q(core.q_to_matrix(pen0) @ [0.4, 0, 0])
    _, q = m.update(np.zeros(3), core.q_mul(roll, pen0), np.zeros(3), tool0)
    assert np.allclose(core.q_to_matrix(q)[:, 2], [1, 0, 0], atol=1e-6)


def test_peso_del_objeto_se_nota_con_la_pinza_cerrada():
    h = core.HapticRenderer(M, gain=0.08, weight_gain=1.0)
    for _ in range(500):
        f = h.update([0, 0, -0.98], np.zeros(3), 0.002, holding=True)
    assert np.isclose(f[1], -0.98, atol=0.02) and np.allclose(f[[0, 2]], 0, atol=1e-6)
    h.reset()
    for _ in range(500):
        f = h.update([0, 0, -0.98], np.zeros(3), 0.002, holding=False)
    assert np.allclose(f, 0)
