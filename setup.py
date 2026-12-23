from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'sensor_health_monitor'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
    (
        'share/ament_index/resource_index/packages',
        ['resource/' + package_name]
    ),
    (
        'share/' + package_name,
        ['package.xml']
    ),
    (
        os.path.join('share', package_name, 'launch'),
        glob('launch/*.launch.py')
    ),
    (
        os.path.join('share', package_name, 'worlds'),
        glob('worlds/*.sdf')
    ),
],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='reyan',
    maintainer_email='reyyanunal18@gmail.com',
    description='ROS 2 based fault-tolerant autonomous patrol robot with sensor health monitoring.',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
    'console_scripts': [
        'virtual_lidar = sensor_health_monitor.virtual_lidar:main',
        'fault_detector = sensor_health_monitor.fault_detector:main',
        'safety_controller = sensor_health_monitor.safety_controller:main',
        'patrol_dashboard = sensor_health_monitor.patrol_dashboard:main',
        'fault_injector = sensor_health_monitor.fault_injector:main',
        'gazebo_fault_detector = sensor_health_monitor.gazebo_fault_detector:main',
        'gazebo_patrol_controller = sensor_health_monitor.gazebo_patrol_controller:main',
    ],
},
)
