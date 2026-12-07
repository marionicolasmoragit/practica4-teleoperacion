"""PC del ROBOT: Gazebo con gen3_ft_sim, objetos, sensor F/T y nodo remoto."""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from kinova_teleop.common import ARM_JOINTS, HOME, robot_description
from kinova_teleop.world import OBJECTS, sdf

FT = '/world/default/model/gen3/joint/joint_7/sensor/wrist_ft_sensor/forcetorque'


def setup(context):
    headless = LaunchConfiguration('headless').perform(context).lower() == 'true'
    sim = share('gen3_ft_sim')
    tmp = tempfile.mkdtemp(prefix='kinova_teleop_')

    # postura inicial lejos de la singularidad (brazo estirado) con la que arranca por defecto
    init = os.path.join(tmp, 'initial_positions.yaml')
    with open(init, 'w') as f:
        yaml.safe_dump(dict(zip(ARM_JOINTS, HOME)), f)
    urdf = robot_description(init)
    urdf = urdf.replace('</robot>', '''<gazebo reference="joint_7">
<sensor name="wrist_ft_sensor" type="force_torque"><always_on>true</always_on>
<update_rate>250</update_rate><force_torque><frame>child</frame>
<measure_direction>child_to_parent</measure_direction></force_torque></sensor></gazebo></robot>''')
    urdf_file = os.path.join(tmp, 'gen3.urdf')
    with open(urdf_file, 'w') as f:
        f.write(urdf)

    resources = [os.path.dirname(share(p)) for p in ('kortex_description', 'robotiq_description')]
    resources.append(os.environ.get('GZ_SIM_RESOURCE_PATH', ''))
    world = os.path.join(sim, 'worlds', 'gen3_ft_world.sdf')
    flags = '-s -r --headless-rendering ' if headless else '-r '

    spawns = [Node(package='ros_gz_sim', executable='create',
                   arguments=['-file', urdf_file, '-name', 'gen3'])]
    bridges = ['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
               FT + '@geometry_msgs/msg/Wrench[gz.msgs.Wrench']
    for name, (_, _, (x, y, z), _, _) in OBJECTS.items():
        spawns.append(Node(package='ros_gz_sim', executable='create', arguments=[
            '-string', sdf(name), '-name', name, '-x', str(x), '-y', str(y), '-z', str(z)]))
        bridges.append(f'/model/{name}/pose@geometry_msgs/msg/Pose[gz.msgs.Pose')

    controllers = [Node(package='controller_manager', executable='spawner', arguments=[c])
                   for c in ('joint_state_broadcaster', 'joint_group_velocity_controller',
                             'gripper_position_controller')]
    return [
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.pathsep.join(resources)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(share('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': flags + world}.items()),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf, 'use_sim_time': True}]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=bridges,
             remappings=[(FT, '/wrist_ft')]),
        TimerAction(period=3.0, actions=spawns),
        TimerAction(period=8.0, actions=controllers + [
            Node(package='gen3_ft_sim', executable='gen3_cartesian_controller', output='screen',
                 parameters=[{'use_sim_time': True, 'urdf_file': urdf_file}])]),
        TimerAction(period=12.0, actions=[
            Node(package='kinova_teleop', executable='robot_node', output='screen')]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false',
                              description='true: Gazebo sin ventana (opción 2)'),
        OpaqueFunction(function=setup)])
