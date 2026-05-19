import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    pkg_path = get_package_share_directory('lab10')
    controllers_yaml = os.path.join(pkg_path, 'config', 'controllers.yaml')
    world_path = os.path.join(pkg_path, 'worlds', 'rover_arm_square.sdf')

    rover_xacro = os.path.join(pkg_path, 'urdf', 'kbot.urdf.xacro')
    rover_description = xacro.process_file(rover_xacro).toxml()

    arm_xacro = os.path.join(pkg_path, 'urdf', 'arm.urdf.xacro')
    arm_description = xacro.process_file(
        arm_xacro,
        mappings={'controller_config': controllers_yaml},
    ).toxml()

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(
                get_package_share_directory('ros_gz_sim'),
                'launch',
                'gz_sim.launch.py',
            )
        ]),
        launch_arguments={
            'gz_args': f'-r --headless-rendering {world_path}',
            'on_exit_shutdown': 'true',
        }.items(),
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            '/arm/approach_scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
        ],
        output='screen',
    )

    rover_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='rover_state_publisher',
        output='screen',
        parameters=[
            {'robot_description': rover_description},
            {'use_sim_time': True},
        ],
    )

    arm_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='arm_state_publisher',
        namespace='arm',
        output='screen',
        parameters=[
            {'robot_description': arm_description},
            {'use_sim_time': True},
        ],
    )

    static_world_to_odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='world_to_odom_publisher',
        arguments=[
            '--x', '0.0',
            '--y', '0.0',
            '--z', '0.0',
            '--roll', '0.0',
            '--pitch', '0.0',
            '--yaw', '0.0',
            '--frame-id', 'world',
            '--child-frame-id', 'odom',
        ],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    odom_tf_broadcaster = Node(
        package='lab10',
        executable='odom_tf_broadcaster',
        name='odom_tf_broadcaster',
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    spawn_rover = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-string',
            rover_description,
            '-name',
            'kbot',
            '-world',
            'rover_arm_square_world',
            '-x',
            '0.0',
            '-y',
            '0.0',
            '-z',
            '0.0',
            '-Y',
            '0.0',
        ],
        output='screen',
    )

    # arm.urdf.xacro applies the adjacent world_to_arm offset; spawn the model
    # at the world origin so Gazebo pose and robot_state_publisher TF agree.
    spawn_arm = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-string',
            arm_description,
            '-name',
            'arm',
            '-world',
            'rover_arm_square_world',
            '-x',
            '0.0',
            '-y',
            '0.0',
            '-z',
            '0.0',
            '-Y',
            '0.0',
        ],
        output='screen',
    )

    controller_loader = Node(
        package='lab10',
        executable='controller_loader',
        name='controller_loader',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    range_sensor_monitor = Node(
        package='lab10',
        executable='range_sensor_monitor',
        name='range_sensor_monitor',
        output='screen',
        parameters=[
            {'use_sim_time': True},
            {'publish_rate': 50.0},
        ],
    )

    rover_square_controller = Node(
        package='lab10',
        executable='rover_square_controller',
        name='rover_square_controller',
        output='screen',
        parameters=[
            {'use_sim_time': True},
            {'side_distance': 2.0},
            {'linear_speed': 0.16},
            {'distance_tolerance': 0.025},
        ],
    )

    arm_trajectory_node = Node(
        package='lab10',
        executable='arm_trajectory_node',
        name='arm_trajectory_node',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    rover_arm_coordinator = Node(
        package='lab10',
        executable='rover_arm_coordinator',
        name='rover_arm_coordinator',
        output='screen',
        parameters=[
            {'use_sim_time': True},
            {'control_rate': 50.0},
        ],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(pkg_path, 'rviz', 'config.rviz')],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    return LaunchDescription([
        gazebo,
        bridge,
        rover_state_publisher,
        arm_state_publisher,
        static_world_to_odom,
        odom_tf_broadcaster,
        TimerAction(period=1.0, actions=[spawn_rover, spawn_arm]),
        TimerAction(
            period=4.0,
            actions=[controller_loader],
        ),
        TimerAction(
            period=5.0,
            actions=[
                range_sensor_monitor,
                rover_square_controller,
                arm_trajectory_node,
            ],
        ),
        TimerAction(period=7.0, actions=[rover_arm_coordinator]),
    ])
