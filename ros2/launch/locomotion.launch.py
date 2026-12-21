from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _config_path(context, argument, package, filename):
    override = LaunchConfiguration(argument).perform(context)
    if override:
        return Path(override)
    return Path(get_package_share_directory(package)) / 'config' / filename


def _start(context):
    servo_path = _config_path(context, 'servo_config', 'servo_node', 'servos.yaml')
    limits_path = _config_path(context, 'joint_limits', 'catixbot_description', 'joint_limits.yaml')
    try:
        servo = yaml.safe_load(servo_path.read_text())['servo_node']['ros__parameters']
        limits = yaml.safe_load(limits_path.read_text())
        joints = servo['joints']
        standing_pose = servo['standing_pose']
        if len(joints) != 8 or len(set(joints)) != 8 or len(standing_pose) != 8:
            raise ValueError('expected eight unique joint names and eight standing angles')
        common = {
            'joints': joints,
            'lower_limits': [float(limits[joint]['lower']) for joint in joints],
            'upper_limits': [float(limits[joint]['upper']) for joint in joints],
            'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
        }
        locomotion = {
            'standing_pose': [float(angle) for angle in standing_pose],
            'command_interval': ParameterValue(LaunchConfiguration('command_interval'), value_type=float),
        }
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as error:
        raise RuntimeError(f'Invalid locomotion configuration ({servo_path}, {limits_path}): {error}') from error

    return [
        Node(package='catix_kinematics', executable='kinematics_node', parameters=[common], output='screen',
             on_exit=[Shutdown(reason='kinematics node exited')]),
        Node(package='catix_kinematics', executable='locomotion_node', parameters=[common, locomotion], output='screen',
             on_exit=[Shutdown(reason='locomotion node exited')]),
        Node(package='catix_kinematics', executable='cmd_vel_adapter',
             parameters=[{'use_sim_time': common['use_sim_time']}], output='screen',
             condition=IfCondition(LaunchConfiguration('enable_cmd_vel'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('enable_cmd_vel', default_value='false'),
        DeclareLaunchArgument('command_interval', default_value='0.02', description='Time between foot targets in seconds.'),
        DeclareLaunchArgument('servo_config', default_value='', description='Override the installed servo configuration.'),
        DeclareLaunchArgument('joint_limits', default_value='', description='Override the installed model joint limits.'),
        OpaqueFunction(function=_start),
    ])
