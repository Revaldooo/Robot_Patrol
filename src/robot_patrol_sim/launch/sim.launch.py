import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc_dir = get_package_share_directory('robot_patrol_description')
    sim_dir = get_package_share_directory('robot_patrol_sim')
    ros_gz_sim_dir = get_package_share_directory('ros_gz_sim')

    xacro_file = os.path.join(desc_dir, 'urdf', 'robot_patrol.urdf.xacro')
    world_file = os.path.join(sim_dir, 'worlds', 'campus_polibatam.sdf')
    bridge_config = os.path.join(sim_dir, 'config', 'gz_bridge.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' use_sim:=true']),
        value_type=str
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Gunakan clock simulasi Gazebo'
        ),

        # 1. Jalankan Gazebo Harmonic dengan world jalan & trotoar outdoor
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(ros_gz_sim_dir, 'launch', 'gz_sim.launch.py')
            ),
            launch_arguments={'gz_args': f'-r {world_file}'}.items(),
        ),

        # 2. Robot State Publisher (mem-publish TF dari URDF robot 4WD PG45)
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': use_sim_time,
            }],
        ),

        # 3. Spawn robot di jalan masuk area kampus (seberang BNI, menghadap selatan ke Gedung Utama)
        Node(
            package='ros_gz_sim',
            executable='create',
            name='spawn_robot_patrol',
            output='screen',
            arguments=[
                '-name', 'robot_patrol',
                '-topic', 'robot_description',
                '-x', '34.5',
                '-y', '74.8',
                '-z', '0.05',
                '-Y', '-1.72',
            ],
        ),

        # 4. ROS-Gazebo Bridge (memetakan topik Gazebo ke topik standar robot real)
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='ros_gz_bridge',
            output='screen',
            parameters=[{
                'config_file': bridge_config,
                'use_sim_time': use_sim_time,
            }],
        ),
    ])
