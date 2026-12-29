import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def _build_gpu_robot(context, *args, **kwargs):
    pkg_dir = get_package_share_directory('robot_patrol_nav')
    mode = LaunchConfiguration('mode').perform(context).strip().lower()
    handheld = LaunchConfiguration('handheld').perform(context).lower() == 'true'
    use_base = (False if handheld else LaunchConfiguration('use_base').perform(context).lower() == 'true')
    use_joystick = (False if handheld else LaunchConfiguration('use_joystick').perform(context).lower() == 'true')
    use_razor_imu = (False if handheld else LaunchConfiguration('use_razor_imu').perform(context).lower() == 'true')
    use_rtabmap_loc = LaunchConfiguration('use_rtabmap_loc').perform(context).lower() == 'true'
    zed_v5 = LaunchConfiguration('zed_wrapper_v5').perform(context).lower() == 'true'
    cam_name = LaunchConfiguration('camera_name').perform(context)
    autostart = LaunchConfiguration('autostart')
    use_viz = LaunchConfiguration('use_viz')
    use_rviz = LaunchConfiguration('use_rviz')

    db_path = os.path.expanduser(LaunchConfiguration('database_path').perform(context))
    map_yaml = os.path.expanduser(LaunchConfiguration('map').perform(context))
    route_graph = os.path.expanduser(LaunchConfiguration('route_graph').perform(context))

    actions = []

    if mode not in ('mapping', 'nav2_2d', 'nav_route'):
        actions.append(
            LogInfo(msg=f"[ERROR] mode='{mode}' tidak valid! Pilih: mapping, nav2_2d, atau nav_route.")
        )
        return actions

    actions.append(
        LogInfo(
            msg=f"[gpu_robot] Mode='{mode}' | ZED SDK GPU (zed_wrapper) | "
                f"handheld={handheld}, base={use_base}, joystick={use_joystick}, razor_imu={use_razor_imu}, v5={zed_v5}"
        )
    )

    if handheld:
        # Mode pegang tangan (tanpa STM32/URDF): hubungkan base_link ke zed_camera_link & sediakan TF optik
        actions.append(
            Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name='base_to_zed_tf',
                arguments=['0.0', '0.0', '0.0', '0.0', '0.0', '0.0', 'base_link', f'{cam_name}_camera_link'],
            )
        )

    # 1. Opsional: Driver STM32 Ethernet + URDF robot_state_publisher
    if use_base:
        try:
            base_dir = get_package_share_directory('robot_patrol_base')
            actions.append(
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(base_dir, 'launch', 'base.launch.py')
                    ),
                    launch_arguments={
                        'stm_ip': LaunchConfiguration('stm_ip'),
                        'stm_port': LaunchConfiguration('stm_port'),
                        'local_port': LaunchConfiguration('local_port'),
                        'wheel_separation_m': LaunchConfiguration('wheel_separation_m'),
                        'skid_angular_gain': LaunchConfiguration('skid_angular_gain'),
                        'min_cmd_norm': LaunchConfiguration('min_cmd_norm'),
                        'publish_tf': 'false',
                        'use_rsp': 'true',
                    }.items(),
                )
            )
        except Exception:
            actions.append(
                LogInfo(msg='[ERROR] Paket robot_patrol_base tidak ditemukan!')
            )

    # 2. Opsional: Kendali Joystick Fisik
    if use_joystick:
        actions.append(
            Node(
                package='robot_patrol_nav',
                executable='joystick_teleop.py',
                name='joystick_teleop',
                output='screen',
                parameters=[{'max_angular': 3.0}],
            )
        )

    # 3. Kamera ZED 2i via ZED SDK GPU (zed_wrapper)
    zed_params = os.path.join(pkg_dir, 'config', 'zed2i_params.yaml')
    try:
        zed_wrapper_dir = get_package_share_directory('zed_wrapper')
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(zed_wrapper_dir, 'launch', 'zed_camera.launch.py')
                ),
                launch_arguments={
                    'camera_model': 'zed2i',
                    'camera_name': cam_name,
                    'publish_urdf': 'true' if handheld else 'false',
                    'ros_params_override_path': zed_params,
                }.items(),
            )
        )
    except Exception:
        actions.append(
            LogInfo(
                msg='[ERROR] Paket zed_wrapper belum terpasang! Launch ini khusus PC/Jetson dengan GPU NVIDIA & ZED SDK.'
            )
        )

    # 4. EKF Sensor Fusion (4 encoder /wheel_odom + BNO08x /stm32/imu/data + ZED GPU VIO)
    ekf_file = 'ekf_real.yaml' if use_razor_imu else 'ekf.yaml'
    ekf_params = os.path.join(pkg_dir, 'config', ekf_file)
    actions.append(
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_params, {'use_sim_time': False}],
        )
    )

    # Topik ZED SDK GPU (v5.1+ Jazzy vs v4 lama)
    ns = f'/{cam_name}/zed_node'
    if zed_v5:
        rgb_topic = f'{ns}/rgb/color/rect/image'
        info_topic = f'{ns}/rgb/color/rect/camera_info'
    else:
        rgb_topic = f'{ns}/rgb/image_rect_color'
        info_topic = f'{ns}/rgb/camera_info'

    rtabmap_params = os.path.join(pkg_dir, 'config', 'rtabmap_params.yaml')
    rtabmap_base_remappings = [
        ('rgb/image', rgb_topic),
        ('rgb/camera_info', info_topic),
        ('depth/image', f'{ns}/depth/depth_registered'),
        ('odom', '/odometry/filtered'),
    ]
    handheld_overrides = (
        {
            'Reg/Force3DoF': 'false',
            'Optimizer/GravitySigma': '0.3',
            'Grid/NormalsSegmentation': 'true',
            'Grid/MaxGroundAngle': '45',
            'Grid/MaxObstacleHeight': '2.2',
            'Grid/FootprintLength': '0.0',
            'Grid/FootprintWidth': '0.0',
            'Grid/FootprintHeight': '0.0',
        }
        if handheld else {}
    )

    # 5A. Mode Mapping (RTAB-Map SLAM -> ~/.ros/rtabmap.db & /map)
    if mode == 'mapping':
        rtabmap_map_overrides = {
            'use_sim_time': False,
            'database_path': db_path,
            'Mem/IncrementalMemory': 'true',
            'Mem/InitWMWithAllNodes': 'false',
            **handheld_overrides,
        }
        actions.extend([
            Node(
                package='rtabmap_slam',
                executable='rtabmap',
                name='rtabmap',
                output='screen',
                parameters=[rtabmap_params, rtabmap_map_overrides],
                remappings=rtabmap_base_remappings,
                arguments=['--delete_db_on_start'],
            ),
            Node(
                package='rtabmap_viz',
                executable='rtabmap_viz',
                name='rtabmap_viz',
                output='screen',
                condition=IfCondition(use_viz),
                parameters=[rtabmap_params, rtabmap_map_overrides],
                remappings=rtabmap_base_remappings,
            ),
        ])

    # 5B. Mode Navigasi (nav2_2d atau nav_route)
    else:
        nav2_bringup_dir = get_package_share_directory('nav2_bringup')
        nav2_params = os.path.join(pkg_dir, 'config', 'nav2_params.yaml')

        if mode == 'nav2_2d':
            # Peta statik 2D dari file .yaml
            actions.extend([
                Node(
                    package='nav2_map_server',
                    executable='map_server',
                    name='map_server',
                    output='screen',
                    parameters=[{
                        'use_sim_time': False,
                        'yaml_filename': map_yaml,
                    }],
                ),
                Node(
                    package='nav2_lifecycle_manager',
                    executable='lifecycle_manager',
                    name='lifecycle_manager_map',
                    output='screen',
                    parameters=[{
                        'use_sim_time': False,
                        'autostart': autostart,
                        'node_names': ['map_server'],
                    }],
                ),
            ])

            # Relokalisasi map -> odom via RTAB-Map tanpa menimpa /map milik map_server
            if use_rtabmap_loc and os.path.exists(db_path):
                actions.append(
                    Node(
                        package='rtabmap_slam',
                        executable='rtabmap',
                        name='rtabmap',
                        output='screen',
                        parameters=[
                            rtabmap_params,
                            {
                                'use_sim_time': False,
                                'database_path': db_path,
                                'Mem/IncrementalMemory': 'false',
                                'Mem/InitWMWithAllNodes': 'true',
                                'Rtabmap/LoopThr': '0.09',
                                'Vis/MinInliers': '12',
                                'Vis/MaxFeatures': '500',
                                'Kp/MaxFeatures': '400',
                                'RGBD/OptimizeMaxError': '3.0',
                                'Rtabmap/DetectionRate': '2.0',
                                **handheld_overrides,
                            },
                        ],
                        remappings=rtabmap_base_remappings + [
                            ('map', '/rtabmap/map'),
                            ('map_updates', '/rtabmap/map_updates'),
                        ],
                    )
                )
            else:
                actions.append(
                    Node(
                        package='tf2_ros',
                        executable='static_transform_publisher',
                        name='map_to_odom_static_tf',
                        arguments=['0.0', '0.0', '0.0', '0.0', '0.0', '0.0', 'map', 'odom'],
                    )
                )

            bt_xml = os.path.join(pkg_dir, 'config', 'navigate_2d_smoothed.xml')
            configured_params = RewrittenYaml(
                source_file=nav2_params,
                param_rewrites={'default_nav_to_pose_bt_xml': bt_xml},
                convert_types=True,
            )

        else:  # mode == 'nav_route'
            actions.append(
                Node(
                    package='rtabmap_slam',
                    executable='rtabmap',
                    name='rtabmap',
                    output='screen',
                    parameters=[
                        rtabmap_params,
                        {
                            'use_sim_time': False,
                            'database_path': db_path,
                            'Mem/IncrementalMemory': 'false',
                            'Mem/InitWMWithAllNodes': 'true',
                            'Rtabmap/LoopThr': '0.09',
                            'Vis/MinInliers': '12',
                            'Vis/MaxFeatures': '500',
                            'Kp/MaxFeatures': '400',
                            'RGBD/OptimizeMaxError': '3.0',
                            'Rtabmap/DetectionRate': '2.0',
                            **handheld_overrides,
                        },
                    ],
                    remappings=rtabmap_base_remappings,
                )
            )
            route_bt_xml = os.path.join(pkg_dir, 'config', 'navigate_with_route.xml')
            configured_params = RewrittenYaml(
                source_file=nav2_params,
                param_rewrites={
                    'default_nav_to_pose_bt_xml': route_bt_xml,
                    'graph_filepath': route_graph,
                },
                convert_types=True,
            )

        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(nav2_bringup_dir, 'launch', 'navigation_launch.py')
                ),
                launch_arguments={
                    'use_sim_time': 'false',
                    'autostart': autostart,
                    'params_file': configured_params,
                }.items(),
            )
        )

    # 6. Opsional: RViz2
    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_dir, 'launch', 'rviz.launch.py')
            ),
            condition=IfCondition(use_rviz),
            launch_arguments={
                'use_sim_time': 'false',
                'show_pointcloud': 'true',
                'zed_wrapper_v5': LaunchConfiguration('zed_wrapper_v5'),
            }.items(),
        )
    )

    return actions


def generate_launch_description():
    pkg_dir = get_package_share_directory('robot_patrol_nav')
    default_db = os.path.expanduser('~/.ros/rtabmap.db')
    default_map = os.path.expanduser('~/Documents/robot_patrol/maps/campus_asli.yaml')
    default_graph = os.path.join(pkg_dir, 'config', 'campus_route.geojson')

    return LaunchDescription([
        DeclareLaunchArgument(
            'mode',
            default_value='mapping',
            description='Mode operasi GPU: mapping | nav2_2d | nav_route'
        ),
        DeclareLaunchArgument('handheld', default_value='false', description='Set true untuk pegang kamera di tangan tanpa STM32/base (6DoF, berlaku untuk mapping maupun nav2)'),
        DeclareLaunchArgument('use_base', default_value='true', description='Jalankan robot_patrol_base (STM32 + URDF) sekaligus'),
        DeclareLaunchArgument('use_joystick', default_value='false', description='Jalankan joystick_teleop.py sekaligus'),
        DeclareLaunchArgument('use_razor_imu', default_value='true', description='Gunakan /stm32/imu/data BNO08x di EKF'),
        DeclareLaunchArgument('zed_wrapper_v5', default_value='true', description='True untuk zed-ros2-wrapper v5.1+ (Jazzy), false untuk v4'),
        DeclareLaunchArgument('camera_name', default_value='zed', description='Namespace kamera ZED 2i'),
        DeclareLaunchArgument('database_path', default_value=default_db, description='Path database RTAB-Map (.db)'),
        DeclareLaunchArgument('map', default_value=default_map, description='Path peta 2D (.yaml) untuk mode nav2_2d'),
        DeclareLaunchArgument('use_rtabmap_loc', default_value='true', description='Relokalisasi map->odom memakai database_path pada mode nav2_2d'),
        DeclareLaunchArgument('route_graph', default_value=default_graph, description='Path graf .geojson untuk mode nav_route'),
        DeclareLaunchArgument('stm_ip', default_value='192.168.0.50', description='IP STM32 W5500'),
        DeclareLaunchArgument('stm_port', default_value='5000', description='Port UDP STM32'),
        DeclareLaunchArgument('local_port', default_value='5001', description='Port UDP lokal'),
        DeclareLaunchArgument('wheel_separation_m', default_value='0.42', description='Jarak roda kiri-kanan (meter)'),
        DeclareLaunchArgument('skid_angular_gain', default_value='1.8', description='Gain belok skid-steer 4WD'),
        DeclareLaunchArgument('min_cmd_norm', default_value='0.16', description='Kompensasi deadband STM32'),
        DeclareLaunchArgument('autostart', default_value='true', description='Auto-aktivasi lifecycle Nav2'),
        DeclareLaunchArgument('use_viz', default_value='false', description='Tampilkan rtabmap_viz saat mode mapping'),
        DeclareLaunchArgument('use_rviz', default_value='false', description='Buka RViz2 otomatis'),
        OpaqueFunction(function=_build_gpu_robot),
    ])
