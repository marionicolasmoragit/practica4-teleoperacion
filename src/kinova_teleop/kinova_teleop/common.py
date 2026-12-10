"""Conversión entre mensajes ROS y numpy, y descripción del robot."""
import os
import subprocess

import numpy as np
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped

# Calibración de ejes del Omni: la escribe calibrate_omni y la lee operator.launch.py.
# TELEOP_WS lo pone teleop.sh (ruta del repositorio dentro del contenedor).
_WS = os.environ.get('TELEOP_WS', '/alumno/Phantom/Practica4')
AXES_FILE = (_WS + '/src/kinova_teleop/config/omni_axes.yaml' if os.path.isdir(_WS)
             else os.path.expanduser('~/omni_axes.yaml'))

ARM_JOINTS = [f'joint_{i}' for i in range(1, 8)]
HOME = [0.0, 0.26, 3.14, -2.27, 0.0, 0.96, 1.57]


def pose_to_np(pose):
    p, o = pose.position, pose.orientation
    return np.array([p.x, p.y, p.z]), np.array([o.x, o.y, o.z, o.w])


def np_to_pose(p, q, stamp, frame='base_link'):
    m = PoseStamped()
    m.header.stamp = stamp
    m.header.frame_id = frame
    m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, p)
    o = m.pose.orientation
    o.x, o.y, o.z, o.w = map(float, q)
    return m


def vec(v3):
    return np.array([v3.x, v3.y, v3.z])


def set_vec(v3, a):
    v3.x, v3.y, v3.z = map(float, a)


def robot_description(initial_positions_file=None):
    """URDF del Gen3 + 2F-140 generado igual que en gen3_ft_sim."""
    share = get_package_share_directory('gen3_ft_sim')
    args = ['xacro', os.path.join(share, 'description', 'gen3_kortex_sim.xacro'),
            'arm:=gen3', 'dof:=7', 'gripper:=robotiq_2f_140', 'gripper_joint_name:=finger_joint',
            'sim_gazebo:=true', 'sim_isaac:=false', 'use_internal_bus_gripper_comm:=false',
            'use_fake_hardware:=false', 'fake_sensor_commands:=false', 'vision:=false', 'prefix:=',
            'simulation_controllers:=' + os.path.join(share, 'config', 'ros2_controllers.yaml')]
    if initial_positions_file:
        args.append('initial_positions_file:=' + initial_positions_file)
    return subprocess.run(args, check=True, capture_output=True, text=True).stdout
