from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


def generate_launch_description():

    gazebo = ExecuteProcess(
        cmd=[
            'ign', 'gazebo', '-r',
            'visualize_lidar.sdf'
        ],
        output='screen'
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        arguments=[
            '/lidar2@sensor_msgs/msg/LaserScan'
            '[ignition.msgs.LaserScan',

            '/model/vehicle_blue/odometry'
            '@nav_msgs/msg/Odometry'
            '[ignition.msgs.Odometry',

            '/model/vehicle_blue/cmd_vel'
            '@geometry_msgs/msg/Twist'
            ']ignition.msgs.Twist'
        ],
        remappings=[
            ('/lidar2', '/scan_raw'),

            (
                '/model/vehicle_blue/odometry',
                '/odom'
            ),

            (
                '/model/vehicle_blue/cmd_vel',
                '/cmd_vel'
            )
        ],
        output='screen'
    )

    fault_injector = Node(
        package='sensor_health_monitor',
        executable='fault_injector',
        name='fault_injector',
        output='screen'
    )

    gazebo_detector = Node(
        package='sensor_health_monitor',
        executable='gazebo_fault_detector',
        name='gazebo_fault_detector',
        output='screen'
    )

    safety_controller = Node(
        package='sensor_health_monitor',
        executable='safety_controller',
        name='safety_controller',
        remappings=[
            ('/cmd_vel', '/patrol_speed_limit')
        ],
        output='screen'
    )
    patrol_controller = Node(
        package='sensor_health_monitor',
        executable='gazebo_patrol_controller',
        name='gazebo_patrol_controller',
        output='screen'
    )
    dashboard = Node(
        package='sensor_health_monitor',
        executable='patrol_dashboard',
        name='patrol_dashboard',
        output='screen'
    )

    return LaunchDescription([
        gazebo,
        bridge,
        fault_injector,
        gazebo_detector,
        safety_controller,
        patrol_controller,
        dashboard
    ])