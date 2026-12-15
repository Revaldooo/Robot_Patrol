import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc_dir = get_package_share_directory('robot_patrol_description')
    xacro_file = os.path.join(desc_dir, 'urdf', 'robot_patrol.urdf.xacro')

    use_rsp = LaunchConfiguration('use_rsp')
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' use_sim:=false']),
        value_type=str
    )

    return LaunchDescription([
        DeclareLaunchArgument('stm_ip', default_value='192.168.0.4', description='IP STM32'),
        DeclareLaunchArgument('stm_port', default_value='2002', description='Port UDP STM32'),
        DeclareLaunchArgument('local_port', default_value='2023', description='Port UDP lokal PC/Jetson'),
        DeclareLaunchArgument('local_ip', default_value='', description='IP lokal bind (kosong = semua interface)'),
        DeclareLaunchArgument('loop_hz', default_value='33.33', description='Frekuensi loop kontrol & UDP (Hz)'),
        DeclareLaunchArgument('rpm_max', default_value='428.0', description='RPM maksimum motor PG45'),
        DeclareLaunchArgument('pwm_max', default_value='225.0', description='Nilai PWM maksimum'),
        DeclareLaunchArgument('pwm_scale', default_value='0.932', description='Faktor kalibrasi PWM'),
        DeclareLaunchArgument('pulses_per_rev', default_value='7500.0', description='PPR encoder per putaran roda'),
        DeclareLaunchArgument('wheel_radius_m', default_value='0.07', description='Jari-jari roda PG45 (meter)'),
        DeclareLaunchArgument('wheel_separation_m', default_value='0.40', description='Jarak roda kiri-kanan (meter)'),
        DeclareLaunchArgument('skid_angular_gain', default_value='1.0', description='Pengali kecepatan belok skid-steer 4WD'),
        DeclareLaunchArgument('publish_tf', default_value='false', description='Set false karena EKF yang mem-publish TF odom->base_link'),
        DeclareLaunchArgument('use_rsp', default_value='true', description='Jalankan robot_state_publisher URDF robot real'),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            condition=IfCondition(use_rsp),
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': False,
            }],
        ),

        Node(
            package='robot_patrol_base',
            executable='stm32_base_node',
            name='stm32_base_node',
            output='screen',
            parameters=[{
                'stm_ip': LaunchConfiguration('stm_ip'),
                'stm_port': LaunchConfiguration('stm_port'),
                'local_port': LaunchConfiguration('local_port'),
                'local_ip': LaunchConfiguration('local_ip'),
                'loop_hz': LaunchConfiguration('loop_hz'),
                'rpm_max': LaunchConfiguration('rpm_max'),
                'pwm_max': LaunchConfiguration('pwm_max'),
                'pwm_scale': LaunchConfiguration('pwm_scale'),
                'pulses_per_rev': LaunchConfiguration('pulses_per_rev'),
                'wheel_radius_m': LaunchConfiguration('wheel_radius_m'),
                'wheel_separation_m': LaunchConfiguration('wheel_separation_m'),
                'skid_angular_gain': LaunchConfiguration('skid_angular_gain'),
                'publish_tf': LaunchConfiguration('publish_tf'),
                'odom_topic': '/wheel_odom',
                'imu_topic': '/stm32/imu/data',
            }],
        ),
    ])
