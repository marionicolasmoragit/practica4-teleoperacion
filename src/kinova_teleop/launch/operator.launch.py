"""PC del OPERADOR: driver del Omni, canal con retardo, control local, interfaz y RViz."""
import os

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from kinova_teleop.common import robot_description


def setup(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)
    on = lambda n: arg(n).lower() == 'true'
    params = [os.path.join(share('kinova_teleop'), 'config', 'teleop.yaml')]
    axes = os.path.expanduser(arg('axes_file'))
    if os.path.isfile(axes):
        params.append(axes)

    nodes = [
        Node(package='kinova_teleop', executable='delay_node', parameters=params, output='screen'),
        Node(package='kinova_teleop', executable='operator_node', parameters=params,
             output='screen'),
    ]
    if on('driver'):
        cfg = arg('driver_config')
        nodes.append(Node(package='sensable_phantom', executable='sensable_phantom',
                          arguments=['-j', cfg] if cfg else [], output='screen'))
    if on('gui'):
        nodes.append(Node(package='kinova_teleop', executable='gui_node', output='screen'))
    if on('rviz'):
        # modelo del robot en el operador, movido por las articulaciones recibidas por el canal
        nodes += [
            Node(package='robot_state_publisher', executable='robot_state_publisher',
                 namespace='op', parameters=[{'robot_description': robot_description(),
                                              'frame_prefix': 'op/'}],
                 remappings=[('joint_states', '/op/joint_states'),
                             ('/tf', '/tf'), ('/tf_static', '/tf_static')]),
            Node(package='rviz2', executable='rviz2', arguments=[
                '-d', os.path.join(share('kinova_teleop'), 'rviz', 'teleop.rviz')]),
        ]
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('driver', default_value='true',
                              description='lanzar el driver del Omni'),
        DeclareLaunchArgument('driver_config', default_value='',
                              description='JSON opcional de sawSensablePhantom'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('axes_file', default_value=(
            '/alumno/Phantom/Practica4/omni_axes.yaml'
            if os.path.isdir('/alumno/Phantom/Practica4') else '~/omni_axes.yaml')),
        OpaqueFunction(function=setup)])
