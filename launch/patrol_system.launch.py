from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    return LaunchDescription([

        Node(
            package='sensor_health_monitor',
            executable='virtual_lidar',
            name='virtual_lidar',
            output='screen'
        ),

        Node(
            package='sensor_health_monitor',
            executable='fault_detector',
            name='fault_detector',
            output='screen'
        ),

        Node(
            package='sensor_health_monitor',
            executable='safety_controller',
            name='safety_controller',
            output='screen'
        ),

        Node(
            package='sensor_health_monitor',
            executable='patrol_dashboard',
            name='patrol_dashboard',
            output='screen'
        )

    ])