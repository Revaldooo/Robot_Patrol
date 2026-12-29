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
        DeclareLaunchArgument('stm_ip', default_value='192.168.0.50', description='IP STM32 W5500 (NET_IP di config.h)'),
        DeclareLaunchArgument('stm_port', default_value='5000', description='Port UDP STM32 (CMD_PORT)'),
        DeclareLaunchArgument('local_port', default_value='5001', description='Port UDP lokal PC/Jetson (TELEM_PORT)'),
        DeclareLaunchArgument('local_ip', default_value='', description='IP lokal bind (kosong = semua interface; PC_IP STM32 adalah 192.168.0.28)'),
        DeclareLaunchArgument('loop_hz', default_value='50.0', description='Frekuensi loop kirim CmdPacket & kontrol (Hz)'),
        DeclareLaunchArgument('rpm_target', default_value='100.0', description='Target RPM jalan lurus pada STM32 (RPM_TARGET)'),
        DeclareLaunchArgument('rpm_target_turn', default_value='110.0', description='Target RPM belok pada STM32 (RPM_TARGET_TURN)'),
        DeclareLaunchArgument('cmd_scale', default_value='1.0', description='Faktor pengali normalisasi v/w (-1000..+1000)'),
        DeclareLaunchArgument('min_cmd_norm', default_value='0.16', description='Kompensasi deadband minimum STM32 (0.15)'),
        DeclareLaunchArgument('invert_linear', default_value='false', description='Balik arah maju/mundur jika terbalik di hardware'),
        DeclareLaunchArgument('invert_angular', default_value='false', description='Balik arah belok jika terbalik di hardware'),
        DeclareLaunchArgument('invert_imu_yaw', default_value='false', description='Balik tanda yaw & gyro Z BNO08x jika terbalik'),
        DeclareLaunchArgument('pulses_per_rev', default_value='537.6', description='Total count encoder per putaran roda (7 PPR x 19.2 gear x 4x quadrature)'),
        DeclareLaunchArgument('wheel_radius_m', default_value='0.07', description='Jari-jari roda PG45 (meter)'),
        DeclareLaunchArgument('wheel_separation_m', default_value='0.42', description='Jarak roda kiri-kanan (meter)'),
        DeclareLaunchArgument('skid_angular_gain', default_value='1.8', description='Pengali kecepatan belok skid-steer 4WD untuk mengatasi gesekan ban'),
        DeclareLaunchArgument('publish_tf', default_value='false', description='Set false karena EKF yang mem-publish TF odom->base_link'),
        DeclareLaunchArgument('publish_gps', default_value='true', description='Publish /stm32/gps/fix jika M10G GNSS aktif di STM32'),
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
                'rpm_target': LaunchConfiguration('rpm_target'),
                'rpm_target_turn': LaunchConfiguration('rpm_target_turn'),
                'cmd_scale': LaunchConfiguration('cmd_scale'),
                'min_cmd_norm': LaunchConfiguration('min_cmd_norm'),
                'invert_linear': LaunchConfiguration('invert_linear'),
                'invert_angular': LaunchConfiguration('invert_angular'),
                'invert_imu_yaw': LaunchConfiguration('invert_imu_yaw'),
                'pulses_per_rev': LaunchConfiguration('pulses_per_rev'),
                'wheel_radius_m': LaunchConfiguration('wheel_radius_m'),
                'wheel_separation_m': LaunchConfiguration('wheel_separation_m'),
                'skid_angular_gain': LaunchConfiguration('skid_angular_gain'),
                'publish_tf': LaunchConfiguration('publish_tf'),
                'publish_gps': LaunchConfiguration('publish_gps'),
                'odom_topic': '/wheel_odom',
                'imu_topic': '/stm32/imu/data',
                'gps_topic': '/stm32/gps/fix',
            }],
        ),
    ])
