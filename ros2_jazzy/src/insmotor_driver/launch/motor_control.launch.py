#!/usr/bin/env python3
"""
因时电缸控制节点启动文件.

Usage:
    ros2 launch insmotor_driver motor_control.launch.py
    ros2 launch insmotor_driver motor_control.launch.py port:=/dev/ttyUSB1
    ros2 launch insmotor_driver motor_control.launch.py motor_id:=2
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """生成启动描述."""
    port_arg = DeclareLaunchArgument(
        'port',
        default_value='/dev/ttyUSB0',
        description='电缸串口设备路径'
    )
    baudrate_arg = DeclareLaunchArgument(
        'baudrate',
        default_value='921600',
        description='通信波特率 (默认 921600)'
    )
    motor_id_arg = DeclareLaunchArgument(
        'motor_id',
        default_value='1',
        description='电缸 ID 地址 (1~254)'
    )

    motor_node = Node(
        package='insmotor_driver',
        executable='motor_node',
        name='insmotor_control_node',
        output='screen',
        parameters=[{
            'port': LaunchConfiguration('port'),
            'baudrate': LaunchConfiguration('baudrate'),
            'motor_id': LaunchConfiguration('motor_id'),
        }],
        emulate_tty=True,   # 支持终端交互式输入
    )

    return LaunchDescription([
        port_arg,
        baudrate_arg,
        motor_id_arg,
        motor_node,
    ])
