import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _select_odom_and_rtabmap(context, *args, **kwargs):
    pkg_dir = get_package_share_directory('robot_patrol_nav')
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_razor_imu = LaunchConfiguration('use_razor_imu').perform(context).lower() == 'true'
    use_ground_truth = LaunchConfiguration('use_ground_truth_odom').perform(context).lower() == 'true'
    use_viz = LaunchConfiguration('use_viz')
    database_path = LaunchConfiguration('database_path')
    is_sim = use_sim_time.perform(context).lower() == 'true'
    zed_v5 = LaunchConfiguration('zed_wrapper_v5').perform(context).lower() == 'true'

    rtabmap_params = os.path.join(pkg_dir, 'config', 'rtabmap_params.yaml')
    if (not is_sim) and zed_v5:
        rgb_topic = '/zed/zed_node/rgb/color/rect/image'
        info_topic = '/zed/zed_node/rgb/color/rect/camera_info'
    else:
        rgb_topic = '/zed/zed_node/rgb/image_rect_color'
        info_topic = '/zed/zed_node/rgb/camera_info'

    remappings = [
        ('rgb/image', rgb_topic),
        ('rgb/camera_info', info_topic),
        ('depth/image', '/zed/zed_node/depth/depth_registered'),
        ('odom', '/odometry/filtered'),
    ]

    nodes = []
    rtabmap_overrides = {
        'use_sim_time': use_sim_time,
        'database_path': database_path,
        'Mem/IncrementalMemory': 'true',
        'Mem/InitWMWithAllNodes': 'false',
    }

    if is_sim and use_ground_truth:
        nodes.append(
            Node(
                package='robot_patrol_nav',
                executable='ground_truth_odom_relay.py',
                name='ground_truth_odom_relay',
                output='screen',
                parameters=[{'use_sim_time': use_sim_time}],
            )
        )
        # Optimasi tambahan untuk loop keliling Gedung Utama (~805 m) agar RAM aman di simulasi
        rtabmap_overrides['RGBD/LinearUpdate'] = '1.0'
        rtabmap_overrides['RGBD/AngularUpdate'] = '0.35'
    else:
        ekf_file = 'ekf.yaml' if (is_sim or not use_razor_imu) else 'ekf_real.yaml'
        ekf_params = os.path.join(pkg_dir, 'config', ekf_file)
        nodes.append(
            Node(
                package='robot_localization',
                executable='ekf_node',
                name='ekf_filter_node',
                output='screen',
                parameters=[ekf_params, {'use_sim_time': use_sim_time}],
            )
        )

    nodes.append(
        Node(
            package='rtabmap_slam',
            executable='rtabmap',
            name='rtabmap',
            output='screen',
            parameters=[rtabmap_params, rtabmap_overrides],
            remappings=remappings,
            arguments=['--delete_db_on_start'],
        )
    )
    nodes.append(
        Node(
            package='rtabmap_viz',
            executable='rtabmap_viz',
            name='rtabmap_viz',
            output='screen',
            condition=IfCondition(use_viz),
            parameters=[rtabmap_params, {'use_sim_time': use_sim_time}],
            remappings=remappings,
        )
    )
    return nodes


def generate_launch_description():
    pkg_dir = get_package_share_directory('robot_patrol_nav')

    use_sim_time = LaunchConfiguration('use_sim_time')
    use_viz = LaunchConfiguration('use_viz')
    use_static_tf = LaunchConfiguration('use_static_tf')
    database_path = LaunchConfiguration('database_path')

    zed_params = os.path.join(pkg_dir, 'config', 'zed2i_params.yaml')

    launch_actions = [
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Set true untuk simulasi Gazebo, false untuk robot real'
        ),
        DeclareLaunchArgument(
            'use_razor_imu',
            default_value='true',
            description='Di robot real, gunakan Razor IMU dari STM32 (/stm32/imu/data)'
        ),
        DeclareLaunchArgument(
            'use_viz',
            default_value='false',
            description='Jalankan rtabmap_viz GUI (set false saat headless di Jetson)'
        ),
        DeclareLaunchArgument(
            'use_static_tf',
            default_value='false',
            description='Set true hanya jika robot real tidak menjalankan robot_state_publisher/URDF'
        ),
        DeclareLaunchArgument(
            'database_path',
            default_value=os.path.expanduser('~/.ros/rtabmap.db'),
            description='Lokasi penyimpanan file database peta RTAB-Map'
        ),
        DeclareLaunchArgument(
            'use_ground_truth_odom',
            default_value='false',
            description='Khusus simulasi: gunakan ground-truth odometry Gazebo (/ground_truth/odom) agar peta bebas drift'
        ),
        DeclareLaunchArgument(
            'zed_wrapper_v5',
            default_value='true',
            description='Di robot real, set true untuk zed-ros2-wrapper v5.1+ (ROS 2 Jazzy), false untuk v4 lama'
        ),

        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_to_zed_tf',
            condition=IfCondition(use_static_tf),
            arguments=['0.20', '0.0', '0.14', '0.0', '0.0', '0.0', 'base_link', 'zed_camera_link'],
        ),

        OpaqueFunction(function=_select_odom_and_rtabmap),
    ]

    try:
        zed_wrapper_dir = get_package_share_directory('zed_wrapper')
        launch_actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(zed_wrapper_dir, 'launch', 'zed_camera.launch.py')
                ),
                condition=UnlessCondition(use_sim_time),
                launch_arguments={
                    'camera_model': 'zed2i',
                    'publish_urdf': 'false',
                    'ros_params_override_path': zed_params,
                }.items(),
            )
        )
    except Exception:
        pass

    return LaunchDescription(launch_actions)
