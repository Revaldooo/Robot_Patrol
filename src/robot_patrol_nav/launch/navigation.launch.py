import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from nav2_common.launch import RewrittenYaml


def _launch_nav2_with_route(context, *args, **kwargs):
    pkg_dir = get_package_share_directory('robot_patrol_nav')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    nav2_bt_dir = get_package_share_directory('nav2_bt_navigator')

    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    use_route_server = LaunchConfiguration('use_route_server').perform(context).lower() == 'true'
    route_graph = LaunchConfiguration('route_graph').perform(context)

    nav2_params = os.path.join(pkg_dir, 'config', 'nav2_params.yaml')
    default_bt_xml = os.path.join(
        nav2_bt_dir, 'behavior_trees', 'navigate_to_pose_w_replanning_and_recovery.xml'
    )
    route_bt_xml = os.path.join(pkg_dir, 'config', 'navigate_with_route.xml')

    route_pkg_available = False
    try:
        get_package_share_directory('nav2_route')
        route_pkg_available = True
    except Exception:
        route_pkg_available = False

    actions = []
    if use_route_server and route_pkg_available:
        configured_params = RewrittenYaml(
            source_file=nav2_params,
            param_rewrites={
                'default_nav_to_pose_bt_xml': route_bt_xml,
                'graph_filepath': route_graph,
            },
            convert_types=True,
        )
        actions.append(LogInfo(msg=f'[robot_patrol_nav] Route Server aktif (via nav2_bringup) dengan graf: {route_graph}'))
    else:
        if use_route_server and not route_pkg_available:
            actions.append(
                LogInfo(
                    msg='[WARN] Paket nav2_route belum terinstall (install: sudo apt install ros-jazzy-nav2-route). '
                        'Fallback ke Nav2 planner standar.'
                )
            )
        configured_params = RewrittenYaml(
            source_file=nav2_params,
            param_rewrites={'default_nav_to_pose_bt_xml': default_bt_xml},
            convert_types=True,
        )

    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_bringup_dir, 'launch', 'navigation_launch.py')
            ),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'autostart': autostart,
                'params_file': configured_params,
            }.items(),
        )
    )
    return actions


def generate_launch_description():
    pkg_dir = get_package_share_directory('robot_patrol_nav')
    default_graph = os.path.join(pkg_dir, 'config', 'campus_route.geojson')

    use_sim_time = LaunchConfiguration('use_sim_time')
    use_razor_imu = LaunchConfiguration('use_razor_imu')
    use_static_tf = LaunchConfiguration('use_static_tf')
    database_path = LaunchConfiguration('database_path')

    return LaunchDescription([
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
            'use_static_tf',
            default_value='false',
            description='Set true hanya jika robot real tidak menjalankan robot_state_publisher/URDF'
        ),
        DeclareLaunchArgument(
            'database_path',
            default_value=os.path.expanduser('~/.ros/rtabmap.db'),
            description='Path file database peta (.db) hasil mapping RTAB-Map'
        ),
        DeclareLaunchArgument(
            'autostart',
            default_value='true',
            description='Otomatis mengaktifkan lifecycle node Nav2'
        ),
        DeclareLaunchArgument(
            'use_route_server',
            default_value='true',
            description='Aktifkan Nav2 Route Server (graf pinggir trotoar & penyeberangan)'
        ),
        DeclareLaunchArgument(
            'route_graph',
            default_value=default_graph,
            description='Path file graf rute .geojson untuk nav2_route'
        ),

        # 1. Jalankan Lokalisasi (ZED 2i + EKF + RTAB-Map localization)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_dir, 'launch', 'localization.launch.py')
            ),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'use_razor_imu': use_razor_imu,
                'use_static_tf': use_static_tf,
                'database_path': database_path,
            }.items(),
        ),

        # 2. Jalankan Nav2 + Route Server
        OpaqueFunction(function=_launch_nav2_with_route),
    ])
