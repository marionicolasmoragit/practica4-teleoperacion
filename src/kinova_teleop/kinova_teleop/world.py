"""Objetos del entorno remoto (única definición para Gazebo, RViz y la interfaz)."""

# nombre: (forma, tamaño [m], posición inicial, color RGB, masa [kg]; 0 = fijo)
OBJECTS = {
    'mesa':       ('box',    (0.40, 0.70, 0.10), (0.62,  0.00, 0.050), (0.55, 0.40, 0.25), 0.0),
    'pared':      ('box',    (0.25, 0.05, 0.40), (0.55, -0.36, 0.200), (0.30, 0.30, 0.35), 0.0),
    'cubo_rojo':  ('box',    (0.06, 0.06, 0.06), (0.55,  0.12, 0.131), (0.85, 0.10, 0.10), 0.10),
    'cubo_verde': ('box',    (0.06, 0.06, 0.06), (0.62, -0.12, 0.131), (0.10, 0.70, 0.15), 0.10),
    'esfera':     ('sphere', (0.07, 0.07, 0.07), (0.68,  0.20, 0.136), (0.10, 0.25, 0.90), 0.08),
}


def sdf(name):
    shape, size, _, color, mass = OBJECTS[name]
    if shape == 'box':
        geom = f'<box><size>{size[0]} {size[1]} {size[2]}</size></box>'
        inertia = [mass / 12 * (size[a] ** 2 + size[b] ** 2) for a, b in ((1, 2), (0, 2), (0, 1))]
    else:
        geom = f'<sphere><radius>{size[0] / 2}</radius></sphere>'
        inertia = [0.4 * mass * (size[0] / 2) ** 2] * 3
    inertial = '' if mass == 0 else (
        f'<inertial><mass>{mass}</mass><inertia><ixx>{inertia[0]}</ixx><iyy>{inertia[1]}</iyy>'
        f'<izz>{inertia[2]}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>')
    rgba = f'{color[0]} {color[1]} {color[2]} 1'
    return f'''<sdf version="1.9"><model name="{name}">
<static>{'true' if mass == 0 else 'false'}</static>
<link name="link">{inertial}
<collision name="c"><geometry>{geom}</geometry>
<surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
<visual name="v"><geometry>{geom}</geometry>
<material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material></visual>
</link>
<plugin filename="gz-sim-pose-publisher-system" name="gz::sim::systems::PosePublisher">
<publish_model_pose>true</publish_model_pose><publish_link_pose>false</publish_link_pose>
<publish_nested_model_pose>true</publish_nested_model_pose><update_frequency>30</update_frequency>
</plugin></model></sdf>'''
