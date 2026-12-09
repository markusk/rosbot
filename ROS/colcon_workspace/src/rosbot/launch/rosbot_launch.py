#!/usr/bin/env python3
import os
import socket

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import EmitEvent
from launch.actions import LogInfo
from launch.actions import OpaqueFunction
from launch.actions import RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_usb_camera_if_available(context, enabled, config_path):
    """Start the configured USB camera when its V4L2 device exists."""
    if socket.gethostname() != 'rosbot':
        return [LogInfo(msg=(
            'USB camera auto-detection only runs on hostname rosbot.'
        ))]

    if enabled.perform(context).lower() not in ('1', 'true', 'yes', 'on'):
        return [LogInfo(msg='USB camera launch disabled by configuration.')]

    path = os.path.expanduser(config_path.perform(context))
    try:
        with open(path, encoding='utf-8') as config_file:
            config = yaml.safe_load(config_file) or {}
        parameters = config['/**']['ros__parameters']
        video_device = os.path.expanduser(parameters['video_device'])
    except (OSError, KeyError, TypeError, yaml.YAMLError) as error:
        return [LogInfo(msg=[
            'USB camera not started: cannot read camera config ',
            path,
            ' (',
            str(error),
            '). Continuing without the camera.',
        ])]

    if not os.path.exists(video_device):
        return [LogInfo(msg=[
            'USB camera not connected at ', video_device,
            '; continuing without the USB camera.',
        ])]

    return [
        LogInfo(msg=[
            'Starting USB camera from ', path,
            ' using device ', video_device,
        ]),
        Node(
            package='v4l2_camera',
            executable='v4l2_camera_node',
            name='logitech_usb_camera',
            output='screen',
            parameters=[path],
        ),
    ]


def generate_launch_description():
    """Describe the core robot nodes and optional joystick input."""
    user_teleop_config = os.path.expanduser(
        '~/.config/rosbot/teleop.yaml')
    package_teleop_config = os.path.join(
        get_package_share_directory('rosbot'), 'config', 'teleop.yaml')
    default_teleop_config = (
        user_teleop_config
        if os.path.isfile(user_teleop_config)
        else package_teleop_config
    )
    teleop_config = LaunchConfiguration('teleop_config')
    usb_camera_config = LaunchConfiguration('usb_camera_config')
    keyboard_enabled = LaunchConfiguration('keyboard_enabled')
    joystick_enabled = LaunchConfiguration('joystick_enabled')
    joy_device_id = LaunchConfiguration('joy_device_id')
    camera_enabled = LaunchConfiguration('camera_enabled')
    laser_enabled = LaunchConfiguration('laser_enabled')
    laser_device = LaunchConfiguration('laser_device')
    laser_baud = LaunchConfiguration('laser_baud')
    laser_frame_id = LaunchConfiguration('laser_frame_id')
    usb_camera_enabled = LaunchConfiguration('usb_camera_enabled')
    keyboard_node = Node(
        package='rosbot',
        executable='TeleopKeyboardNode',
        name='teleop_keyboard',
        output='screen',
        emulate_tty=True,
        condition=IfCondition(keyboard_enabled),
        parameters=[teleop_config],
    )
    joystick_node = Node(
        package='rosbot',
        executable='TeleopJoystickNode',
        name='teleop_joystick',
        condition=IfCondition(joystick_enabled),
        output='screen',
        parameters=[teleop_config],
    )
    nodes = [
        DeclareLaunchArgument('keyboard_enabled', default_value='true'),
        DeclareLaunchArgument('joystick_enabled', default_value='false'),
        DeclareLaunchArgument('joy_device_id', default_value='0'),
        DeclareLaunchArgument('camera_enabled', default_value='false'),
        DeclareLaunchArgument('usb_camera_enabled', default_value='true'),
        DeclareLaunchArgument(
            'usb_camera_config',
            default_value=os.path.join(
                get_package_share_directory('rosbot'),
                'config',
                'logitech_c920.yaml',
            ),
            description='ROS parameter YAML for the Logitech USB camera',
        ),
        DeclareLaunchArgument('laser_enabled', default_value='false'),
        DeclareLaunchArgument('laser_device', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('laser_baud', default_value='115200'),
        DeclareLaunchArgument(
            'teleop_config', default_value=default_teleop_config,
            description=(
                'Path to the ROS parameter YAML file for teleoperation'),
        ),
        LogInfo(msg=['Teleoperation config: ', teleop_config]),
        RegisterEventHandler(
            OnProcessExit(
                target_action=keyboard_node,
                on_exit=[
                    EmitEvent(
                        event=Shutdown(
                            reason='Keyboard teleoperation exited')),
                ],
            ),
            condition=IfCondition(keyboard_enabled),
        ),
        RegisterEventHandler(
            OnProcessExit(
                target_action=joystick_node,
                on_exit=[
                    EmitEvent(
                        event=Shutdown(
                            reason='Joystick teleoperation exited')),
                ],
            ),
            condition=IfCondition(joystick_enabled),
        ),
        Node(
            package='rosbot',
            executable='MotorControllerNode',
            name='motor_controller',
            output='screen',
            emulate_tty=True,
        ),
        Node(
            package='rosbot',
            executable='TeleopArbitratorNode',
            name='teleop_arbitrator',
            output='screen',
        ),
        keyboard_node,
        joystick_node,
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            parameters=[{
                'device_id': ParameterValue(joy_device_id, value_type=int),
            }],
            condition=IfCondition(joystick_enabled),
            output='screen',
        ),
    ]

    if socket.gethostname() == 'rosbot':
        nodes.append(
            Node(
                package='camera_ros',
                executable='camera_node',
                name='camera',
                condition=IfCondition(camera_enabled),
                output='screen',
            )
        )
        nodes.append(
            Node(
                package='urg_node',
                executable='urg_node_driver',
                name='urg_node',
                parameters=[{
                    'serial_port': laser_device,
                    'serial_baud': ParameterValue(laser_baud, value_type=int),
                    'laser_frame_id': laser_frame_id,
                }],
                condition=IfCondition(laser_enabled),
                output='screen',
            )
        )

    nodes.append(
        OpaqueFunction(
            function=launch_usb_camera_if_available,
            args=[usb_camera_enabled, usb_camera_config],
        )
    )

    return LaunchDescription(nodes)
