import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import xacro

def generate_launch_description():
    pkg_path = get_package_share_directory('lab10')
    
    # 1. Process URDF
    xacro_file = os.path.join(pkg_path, 'urdf', 'kbot.urdf.xacro')
    robot_description_raw = xacro.process_file(xacro_file).toxml()

    # 2. Robot State Publisher
    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description_raw, 'use_sim_time': True}]
    )

    # 3. Gazebo Sim
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')]),
        launch_arguments={'gz_args': '-r empty.sdf'}.items(),
    )

    # 4. Spawn Robot
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'kbot', '-world', 'empty', '-z', '0.1'],
        output='screen'
    )

    # 5. ROS-GZ Bridge (Updated to include ultrasonic_scan)
    bridge = Node(
      package='ros_gz_bridge',
      executable='parameter_bridge',
      arguments=[
        '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
        '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
        '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        '/ultrasonic_scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan' # Added here
        ],
      output='screen'
    )

    # 6. Controllers
    #joint_state_broadcaster_spawner = Node(
    #   package="controller_manager",
    #   executable="spawner",
    #   arguments=["joint_state_broadcaster"],
    #)

    #diff_drive_controller_spawner = Node(
    #   package="controller_manager",
    #   executable="spawner",
    #   arguments=["diff_drive_controller"],
    #)

    return LaunchDescription([
       gazebo,
        node_robot_state_publisher,
        spawn_robot,
        bridge
    ])
