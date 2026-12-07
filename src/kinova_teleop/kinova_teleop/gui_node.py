"""Interfaz del operador (PyQt5): estado local y remoto, fuerza, retardo y ajustes."""
import json
import math
import signal
import sys
from collections import deque

import rclpy
from PyQt5.QtCore import QPointF, QRectF, Qt, QTimer
from PyQt5.QtGui import QColor, QFont, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import (QApplication, QCheckBox, QGridLayout, QGroupBox, QHBoxLayout,
                             QLabel, QProgressBar, QPushButton, QSlider, QVBoxLayout, QWidget)
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

from .common import ARM_JOINTS
from .world import OBJECTS

# límites articulares del Gen3 [grados]; None = giro continuo
LIMITS = [None, 128.9, None, 147.8, None, 120.3, None]


class MapView(QWidget):
    """Proyección 2D (planta o alzado) del extremo, la consigna y los objetos."""

    def __init__(self, title, axes, lims):
        super().__init__()
        self.title, self.axes, self.lims = title, axes, lims
        self.state = None
        self.setMinimumSize(330, 300)

    def paintEvent(self, _):
        qp = QPainter(self)
        qp.setRenderHint(QPainter.Antialiasing)
        qp.fillRect(self.rect(), QColor(30, 30, 34))
        (hmin, hmax), (vmin, vmax) = self.lims
        s = min(self.width() / (hmax - hmin), self.height() / (vmax - vmin))
        h_axis, v_axis = self.axes
        off_x = (self.width() - s * (hmax - hmin)) / 2  # dibujo centrado

        def px(p):
            h = p[h_axis[0]] * h_axis[1]
            return QPointF(off_x + (h - hmin) * s, self.height() - (p[v_axis] - vmin) * s)

        qp.setPen(QColor(200, 200, 200))
        qp.drawText(8, 16, self.title)
        st = self.state
        if not st:
            return
        for name, (shape, size, _p, color, _m) in OBJECTS.items():
            c = px(st['objects'][name])
            w, h = size[h_axis[0]] * s, size[v_axis] * s
            qp.setBrush(QColor.fromRgbF(*color, 0.75))
            qp.setPen(Qt.NoPen)
            draw = qp.drawEllipse if shape == 'sphere' else qp.drawRect
            draw(QRectF(c.x() - w / 2, c.y() - h / 2, w, h))
        qp.setBrush(QColor(90, 90, 90))
        qp.drawEllipse(px((0, 0, 0)), 0.046 * s, 0.046 * s)
        if st['robot'] and st['target']:
            r, t = px(st['robot']), px(st['target'])
            # dirección del extremo: eje z del marco de la herramienta
            x, y, z, w = st['robot'][3:7]
            d = (2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y))
            tip = [st['robot'][i] + 0.2 * d[i] for i in range(3)]
            qp.setPen(QPen(QColor(0, 200, 255), 4))
            qp.drawLine(r, px(tip))
            qp.setBrush(QColor(0, 200, 255))
            qp.drawEllipse(r, 6, 6)
            qp.setBrush(Qt.NoBrush)
            qp.setPen(QPen(QColor(255, 220, 0), 2))
            qp.drawEllipse(t, 9, 9)
            f = st['force']
            end = [st['robot'][i] + 0.01 * f[i] for i in range(3)]
            qp.setPen(QPen(QColor(255, 60, 220), 3))
            qp.drawLine(r, px(end))
            # altura del extremo respecto a la mesa
            qp.setPen(QColor(220, 220, 220))
            qp.drawText(8, self.height() - 8,
                        'azul: extremo   amarillo: consigna   rosa: fuerza')


class Plot(QWidget):
    def __init__(self, title, names, vmax):
        super().__init__()
        self.title, self.names, self.vmax = title, names, vmax
        self.data = [deque(maxlen=200) for _ in names]
        self.setMinimumHeight(110)

    def add(self, values):
        for d, v in zip(self.data, values):
            d.append(v)
        self.update()

    def paintEvent(self, _):
        qp = QPainter(self)
        qp.fillRect(self.rect(), QColor(30, 30, 34))
        top = max([self.vmax] + [max(d) for d in self.data if d])
        colors = [QColor(255, 60, 220), QColor(0, 220, 120)]
        qp.setPen(QColor(200, 200, 200))
        qp.drawText(8, 14, f'{self.title}   (máx. escala {top:.1f})')
        for i, d in enumerate(self.data):
            qp.setPen(QPen(colors[i], 2))
            qp.drawText(8 + 180 * i, 30, f'{self.names[i]}: {d[-1]:.2f}' if d else self.names[i])
            qp.drawPolyline(QPolygonF([
                QPointF(k * self.width() / 199, self.height() - v / top * (self.height() - 36))
                for k, v in enumerate(d)]))


class Gui(QWidget):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.state, self.joints = None, None
        self.age = 100
        self.setWindowTitle('Teleoperación Kinova Gen3 - PHANTOM Omni')
        node.create_subscription(String, '/op/status', self.on_status, 1)
        node.create_subscription(JointState, '/op/joint_states', self.on_joints, 1)
        self.pub_cmd = node.create_publisher(String, '/op/command', 10)
        self.pub_channel = node.create_publisher(Float64MultiArray, '/op/channel_config', 1)

        root = QVBoxLayout(self)
        self.banner = QLabel('Esperando datos...')
        self.banner.setAlignment(Qt.AlignCenter)
        self.banner.setFont(QFont('Sans', 14, QFont.Bold))
        root.addWidget(self.banner)

        views = QHBoxLayout()
        # planta: vista desde arriba (arriba = +X, derecha = -Y); alzado: lateral (X, Z)
        self.top = MapView('PLANTA (vista superior)', ((1, -1), 0), ((-0.6, 0.6), (-0.1, 1.0)))
        self.side = MapView('ALZADO (vista lateral)', ((0, 1), 2), ((-0.2, 1.0), (-0.05, 1.05)))
        views.addWidget(self.top)
        views.addWidget(self.side)
        root.addLayout(views, 3)

        info = QHBoxLayout()
        pos = QGroupBox('Posiciones')
        grid = QGridLayout(pos)
        for c, t in enumerate(['', 'X', 'Y', 'Z', 'Rx°', 'Ry°', 'Rz°']):
            grid.addWidget(QLabel(f'<b>{t}</b>'), 0, c)
        self.cells = {}
        for r, (key, label) in enumerate([('omni', 'Omni (local) [m]'),
                                          ('target', 'Consigna [m]'),
                                          ('robot', 'Robot (remoto) [m]')], 1):
            grid.addWidget(QLabel(label), r, 0)
            self.cells[key] = [QLabel('--') for _ in range(6)]
            for c, lab in enumerate(self.cells[key], 1):
                lab.setMinimumWidth(52)
                grid.addWidget(lab, r, c)
        info.addWidget(pos)
        jbox = QGroupBox('Articulaciones del robot remoto')
        jgrid = QGridLayout(jbox)
        self.bars = []
        for i, name in enumerate(ARM_JOINTS):
            bar = QProgressBar()
            lim = LIMITS[i] or 180
            bar.setRange(int(-lim), int(lim))
            bar.setTextVisible(False)
            value = QLabel('--')
            value.setMinimumWidth(110)
            jgrid.addWidget(QLabel(name), i, 0)
            jgrid.addWidget(bar, i, 1)
            jgrid.addWidget(value, i, 2)
            self.bars.append((bar, value))
        info.addWidget(jbox)
        root.addLayout(info)

        plots = QHBoxLayout()
        self.p_force = Plot('Fuerza [N]', ['robot', 'en el Omni'], 5.0)
        self.p_error = Plot('Seguimiento', ['error [cm]', 'RTT [x100 ms]'], 5.0)
        plots.addWidget(self.p_force)
        plots.addWidget(self.p_error)
        root.addLayout(plots, 1)

        ctl = QGroupBox('Ajustes')
        g = QGridLayout(ctl)
        self.sliders = {}
        rows = [('scale', 'Escala de movimiento', 5, 50, 25, 0.1, 'x'),
                ('gain', 'Ganancia de fuerza', 0, 30, 8, 0.01, ''),
                ('weight', 'Ganancia del peso', 0, 30, 10, 0.1, ''),
                ('delay', 'Retardo por sentido', 0, 1000, 0, 1, ' ms'),
                ('jitter', 'Jitter', 0, 200, 0, 1, ' ms'),
                ('loss', 'Pérdida de paquetes', 0, 50, 0, 1, ' %')]
        for r, (key, label, lo, hi, start, k, unit) in enumerate(rows):
            sl, val = QSlider(Qt.Horizontal), QLabel()
            sl.setRange(lo, hi)
            sl.setValue(start)
            show = lambda v, val=val, k=k, unit=unit: val.setText(f'{v * k:g}{unit}')
            sl.valueChanged.connect(show)
            sl.valueChanged.connect(lambda _v, key=key: self.send(key))
            show(start)
            g.addWidget(QLabel(label), r, 0)
            g.addWidget(sl, r, 1)
            g.addWidget(val, r, 2)
            self.sliders[key] = (sl, k)
        self.comp = QCheckBox('Controlador compensa el retardo')
        self.comp.setChecked(True)
        self.comp.toggled.connect(lambda v: self.command(compensate=v))
        g.addWidget(self.comp, 0, 3)
        for r, (text, fn) in enumerate([
                ('Volver a la posición inicial', lambda: self.command(home=True)),
                ('Abrir pinza', lambda: self.command(gripper=0.0)),
                ('Cerrar pinza', lambda: self.command(gripper=1.0))], 1):
            b = QPushButton(text)
            b.clicked.connect(fn)
            g.addWidget(b, r, 3)
        root.addWidget(ctl)

        timer = QTimer(self)
        timer.timeout.connect(self.tick)
        timer.start(20)
        self.n = 0

    def command(self, **kw):
        self.pub_cmd.publish(String(data=json.dumps(kw)))

    def send(self, key):
        val = lambda k: self.sliders[k][0].value() * self.sliders[k][1]
        if key == 'scale':
            self.command(scale=val('scale'))
        elif key == 'gain':
            self.command(force_gain=val('gain'))
        elif key == 'weight':
            self.command(weight_gain=val('weight'))
        else:
            self.pub_channel.publish(Float64MultiArray(
                data=[float(val(k)) for k in ('delay', 'jitter', 'loss')]))

    def on_status(self, msg):
        self.state, self.age = json.loads(msg.data), 0

    def on_joints(self, msg):
        self.joints = msg

    def tick(self):
        for _ in range(10):
            rclpy.spin_once(self.node, timeout_sec=0)
        self.n += 1
        if self.n % 5:
            return
        self.age += 1
        st = self.state
        if st is None:
            return
        err = 0.0
        if st['robot'] and st['target']:
            err = math.dist(st['robot'][:3], st['target'][:3])
        force = math.hypot(*st['force'])
        if self.age > 10 or not st['link_ok']:
            text, color = 'SIN COMUNICACIÓN CON EL ROBOT', '#b00020'
        elif st['omni_dup']:
            text, color = 'DOS DRIVERS DEL OMNI: cierra el que sobra', '#b00020'
        elif st.get('omni_homed') is False:
            text, color = 'OMNI SIN CALIBRAR: mete el lápiz en el tintero unos segundos', '#d35400'
        elif not st['omni_ok']:
            text, color = 'SIN DATOS DEL OMNI', '#b00020'
        elif force > 25:
            text, color = f'FUERZA ALTA: {force:.0f} N - retírate', '#d35400'
        elif st['clutch']:
            text, color = 'MOVIENDO (botón delantero pulsado)', '#1e7d32'
        else:
            text, color = 'EN PAUSA - mantén el botón delantero para mover', '#455a64'
        grip = 'cerrada' if st['gripper'] > 0.5 else 'abierta'
        self.banner.setText(f'{text}   |   pinza {grip}   |   RTT {1000 * st["rtt"]:.0f} ms')
        self.banner.setStyleSheet(f'background:{color}; color:white; padding:6px;')
        for key, labels in self.cells.items():
            p = st[key]
            if p:
                x, y, z, w = p[3:7]
                rpy = (math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
                       math.asin(max(-1, min(1, 2 * (w * y - z * x)))),
                       math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
                values = [f'{v:+.3f}' for v in p[:3]] + [f'{math.degrees(a):+.0f}' for a in rpy]
                for lab, v in zip(labels, values):
                    lab.setText(v)
        if self.joints:
            q = dict(zip(self.joints.name, self.joints.position))
            for (bar, lab), name, lim in zip(self.bars, ARM_JOINTS, LIMITS):
                deg = math.degrees(math.atan2(math.sin(q[name]), math.cos(q[name])))
                bar.setValue(int(deg))
                near = lim is not None and abs(deg) > lim - 10
                lab.setText(f'{deg:+7.1f}°' + ('  ¡LÍMITE!' if near else ''))
                lab.setStyleSheet('color:red; font-weight:bold' if near else '')
        self.p_force.add([force, math.hypot(*st['omni_force'])])
        self.p_error.add([100 * err, 10 * st['rtt']])
        for view in (self.top, self.side):
            view.state = st
            view.update()


def main():
    rclpy.init()
    signal.signal(signal.SIGINT, signal.SIG_DFL)
    app = QApplication(sys.argv)
    gui = Gui(rclpy.create_node('teleop_gui'))
    gui.resize(1000, 900)
    gui.show()
    sys.exit(app.exec_())
