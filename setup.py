from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'lab10'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README_ROVER_ARM_TASK.md']),
        # Install launch files
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        # Install ALL urdf/xacro files
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
        # Install config files (YAML)
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        # Install Gazebo worlds
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
        # Install RViz config
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        # Install python scripts
        (os.path.join('share', package_name, 'scripts'), glob('scripts/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='asad',
    maintainer_email='pc22376.asad@gmail.com',
    description='Four-wheel rover and 3-DOF arm simulation for ROS 2 Jazzy',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'arm_trajectory_node = lab10.arm_trajectory_node:main',
            'controller_loader = lab10.controller_loader:main',
            'odom_tf_broadcaster = lab10.odom_tf_broadcaster:main',
            'range_sensor_monitor = lab10.range_sensor_monitor:main',
            'rover_arm_coordinator = lab10.rover_arm_coordinator:main',
            'rover_square_controller = lab10.rover_square_controller:main',
        ],
    },
)
