import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def _build_nav2_2d_nodes(context, *args, **kwargs):
    pkg_dir = get_package_share_directory('robot_patrol_nav')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')

    use_sim_time = LaunchConfiguration('use_sim_time')
    is_sim = use_sim_time.perform(context).lower() == 'true'
    cpu_stereo = LaunchConfiguration('cpu_stereo').perform(context).lower() == 'true'
    resolution = LaunchConfiguration('resolution').perform(context)
    fps = float(LaunchConfiguration('fps').perform(context))
    video_dev = LaunchConfiguration('video_device').perform(context)
    calib_file = LaunchConfiguration('calib_file').perform(context)
    synthetic_test = LaunchConfiguration('synthetic_test').perform(context).lower() == 'true'
    handheld = LaunchConfiguration('handheld').perform(context).lower() == 'true'
    use_razor_imu = (False if handheld else LaunchConfiguration('use_razor_imu').perform(context).lower() == 'true')
    use_static_tf = (True if handheld else LaunchConfiguration('use_static_tf').perform(context).lower() == 'true')
    use_rtabmap_loc = LaunchConfiguration('use_rtabmap_loc').perform(context).lower() == 'true'
    use_route_server = LaunchConfiguration('use_route_server').perform(context).lower() == 'true'
    route_graph = LaunchConfiguration('route_graph').perform(context)
    autostart = LaunchConfiguration('autostart')
    use_rviz = LaunchConfiguration('use_rviz')
    zed_v5 = LaunchConfiguration('zed_wrapper_v5').perform(context).lower() == 'true'

    map_yaml = os.path.expanduser(LaunchConfiguration('map').perform(context))
    db_path = os.path.expanduser(LaunchConfiguration('database_path').perform(context))

    actions = []

    if not os.path.exists(map_yaml):
        actions.append(LogInfo(msg=f'[WARN] File peta 2D tidak ditemukan: {map_yaml}'))

    # 1. Nav2 Map Server untuk mem-publish peta 2D (.yaml/.pgm) ke /map
    actions.extend([
        LogInfo(msg=f'[navigation_2d] Memuat peta 2D dari: {map_yaml}'),
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'yaml_filename': map_yaml,
            }],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_map',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'autostart': autostart,
                'node_names': ['map_server'],
            }],
        ),
    ])

    # 2. Sensor ZED 2i (mode real: CPU stereo OpenCV atau zed_wrapper CUDA)
    if not is_sim:
        if use_static_tf:
            z_off = '0.0' if handheld else '0.14'
            x_off = '0.0' if handheld else '0.20'
            actions.append(
                Node(
                    package='tf2_ros',
                    executable='static_transform_publisher',
                    name='base_to_zed_tf',
                    arguments=[x_off, '0.0', z_off, '0.0', '0.0', '0.0', 'base_link', 'zed_camera_link'],
                )
            )
            actions.append(
                Node(
                    package='tf2_ros',
                    executable='static_transform_publisher',
                    name='zed_cam_to_optical_tf',
                    arguments=['0.0', '0.0', '0.0', '-1.570796', '0.0', '-1.570796', 'zed_camera_link', 'zed_left_camera_optical_frame'],
                )
            )

        if cpu_stereo:
            stereo_remappings = [
                ('left/image_rect', '/zed/zed_node/left/image_rect_color'),
                ('right/image_rect', '/zed/zed_node/right/image_rect_color'),
                ('left/camera_info', '/zed/zed_node/left/camera_info'),
                ('right/camera_info', '/zed/zed_node/right/camera_info'),
                ('odom', '/zed/zed_node/odom'),
            ]
            actions.extend([
                Node(
                    package='robot_patrol_nav',
                    executable='zed_open_capture_stereo.py',
                    name='zed_open_capture_stereo',
                    output='screen',
                    parameters=[{
                        'camera_name': 'zed',
                        'resolution': resolution,
                        'fps': fps,
                        'video_device': video_dev,
                        'calib_file': calib_file,
                        'frame_id': 'zed_left_camera_optical_frame',
                        'synthetic_test': synthetic_test,
                    }],
                ),
                Node(
                    package='rtabmap_odom',
                    executable='stereo_odometry',
                    name='stereo_odometry',
                    output='screen',
                    parameters=[{
                        'use_sim_time': False,
                        'frame_id': 'base_link',
                        'odom_frame_id': 'odom',
                        'publish_tf': False,
                        'approx_sync': False,
                        'wait_for_transform': 0.2,
                        'qos': 1,
                        'qos_camera_info': 1,
                        'Odom/Strategy': '0',
                        'Odom/ResetCountdown': '1',
                        'Vis/FeatureType': '8',
                        'Vis/MaxFeatures': '500',
                        'Vis/MinInliers': '12',
                        'Stereo/MaxDisparity': '128.0',
                    }],
                    remappings=stereo_remappings,
                ),
                Node(
                    package='rtabmap_util',
                    executable='point_cloud_xyzrgb',
                    name='zed_cpu_pointcloud',
                    output='screen',
                    parameters=[{
                        'use_sim_time': False,
                        'approx_sync': False,
                        'decimation': 4,
                        'voxel_size': 0.05,
                        'min_depth': 0.40,
                        'max_depth': 4.0,
                        'filter_nans': True,
                        'noise_filter_radius': 0.15,
                        'noise_filter_min_neighbors': 8,
                        'StereoBM/Disp12MaxDiff': '1',
                        'StereoBM/TextureThreshold': '20',
                        'StereoBM/UniquenessRatio': '20',
                        'StereoBM/SpeckleWindowSize': '150',
                        'StereoBM/SpeckleRange': '2',
                        'qos': 1,
                        'qos_camera_info': 1,
                    }],
                    remappings=[
                        ('left/image', '/zed/zed_node/left/image_rect_color'),
                        ('right/image', '/zed/zed_node/right/image_rect_color'),
                        ('left/camera_info', '/zed/zed_node/left/camera_info'),
                        ('right/camera_info', '/zed/zed_node/right/camera_info'),
                        ('cloud', '/zed/zed_node/point_cloud/cloud_registered'),
                    ],
                ),
            ])
        else:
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
                            'publish_urdf': 'false',
                            'ros_params_override_path': zed_params,
                        }.items(),
                    )
                )
            except Exception:
                actions.append(
                    LogInfo(
                        msg='[WARN] Paket zed_wrapper tidak ditemukan. Gunakan cpu_stereo:=true jika berjalan di laptop tanpa ZED SDK.'
                    )
                )

    # 3. EKF Sensor Fusion (odom -> base_link)
    ekf_file = 'ekf.yaml' if (is_sim or not use_razor_imu) else 'ekf_real.yaml'
    ekf_params = os.path.join(pkg_dir, 'config', ekf_file)
    actions.append(
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_params, {'use_sim_time': use_sim_time}],
        )
    )

    # 4. Lokalisasi TF map -> odom (RTAB-Map localization tanpa menimpa /map milik map_server, atau static TF fallback)
    if use_rtabmap_loc and os.path.exists(db_path):
        rtabmap_params = os.path.join(pkg_dir, 'config', 'rtabmap_params.yaml')
        if (not is_sim) and cpu_stereo:
            rtabmap_remappings = [
                ('left/image_rect', '/zed/zed_node/left/image_rect_color'),
                ('right/image_rect', '/zed/zed_node/right/image_rect_color'),
                ('left/camera_info', '/zed/zed_node/left/camera_info'),
                ('right/camera_info', '/zed/zed_node/right/camera_info'),
                ('odom', '/odometry/filtered'),
                ('map', '/rtabmap/map'),
                ('map_updates', '/rtabmap/map_updates'),
            ]
            rtabmap_overrides = {
                'use_sim_time': False,
                'database_path': db_path,
                'subscribe_stereo': True,
                'subscribe_depth': False,
                'subscribe_rgb': False,
                'approx_sync': False,
                'qos_image': 1,
                'qos_camera_info': 1,
                'qos_odom': 1,
                'Mem/IncrementalMemory': 'false',
                'Mem/InitWMWithAllNodes': 'true',
                'Rtabmap/LoopThr': '0.09',
                'Vis/MinInliers': '12',
                'Vis/MaxFeatures': '500',
                'Kp/MaxFeatures': '400',
                'RGBD/OptimizeMaxError': '3.0',
                'Rtabmap/DetectionRate': '2.0',
                **({
                    'Reg/Force3DoF': 'false',
                    'Optimizer/GravitySigma': '0.3',
                    'Grid/NormalsSegmentation': 'true',
                    'Grid/MaxGroundAngle': '45',
                } if handheld else {}),
            }
        else:
            if (not is_sim) and zed_v5:
                rgb_topic = '/zed/zed_node/rgb/color/rect/image'
                info_topic = '/zed/zed_node/rgb/color/rect/camera_info'
            else:
                rgb_topic = '/zed/zed_node/rgb/image_rect_color'
                info_topic = '/zed/zed_node/rgb/camera_info'
            rtabmap_remappings = [
                ('rgb/image', rgb_topic),
                ('rgb/camera_info', info_topic),
                ('depth/image', '/zed/zed_node/depth/depth_registered'),
                ('odom', '/odometry/filtered'),
                ('map', '/rtabmap/map'),
                ('map_updates', '/rtabmap/map_updates'),
            ]
            rtabmap_overrides = {
                'use_sim_time': use_sim_time,
                'database_path': db_path,
                'Mem/IncrementalMemory': 'false',
                'Mem/InitWMWithAllNodes': 'true',
                'Rtabmap/LoopThr': '0.05' if is_sim else '0.09',
                'Vis/MinInliers': '8' if is_sim else '12',
                'Vis/MaxFeatures': '500',
                'Kp/MaxFeatures': '400',
                'RGBD/OptimizeMaxError': '5.0' if is_sim else '3.0',
                'Rtabmap/DetectionRate': '2.0',
            }

        actions.append(LogInfo(msg=f'[navigation_2d] Lokalisasi visual RTAB-Map aktif (TF map->odom) dari: {db_path}'))
        actions.append(
            Node(
                package='rtabmap_slam',
                executable='rtabmap',
                name='rtabmap',
                output='screen',
                parameters=[rtabmap_params, rtabmap_overrides],
                remappings=rtabmap_remappings,
            )
        )
    else:
        reason = 'use_rtabmap_loc:=false' if not use_rtabmap_loc else f'database {db_path} belum ada'
        actions.append(LogInfo(msg=f'[navigation_2d] Memakai static TF map->odom (0,0,0) karena {reason}'))
        actions.append(
            Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name='map_to_odom_static_tf',
                arguments=['0.0', '0.0', '0.0', '0.0', '0.0', '0.0', 'map', 'odom'],
                parameters=[{'use_sim_time': use_sim_time}],
            )
        )

    # 5. Nav2 Stack
    nav2_params = os.path.join(pkg_dir, 'config', 'nav2_params.yaml')
    default_bt_xml = os.path.join(pkg_dir, 'config', 'navigate_2d_smoothed.xml')
    route_bt_xml = os.path.join(pkg_dir, 'config', 'navigate_with_route.xml')

    route_pkg_available = False
    try:
        get_package_share_directory('nav2_route')
        route_pkg_available = True
    except Exception:
        route_pkg_available = False

    if use_route_server and route_pkg_available:
        configured_params = RewrittenYaml(
            source_file=nav2_params,
            param_rewrites={
                'default_nav_to_pose_bt_xml': route_bt_xml,
                'graph_filepath': route_graph,
            },
            convert_types=True,
        )
        actions.append(LogInfo(msg=f'[navigation_2d] Route Server aktif dengan graf: {route_graph}'))
    else:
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

    # 6. RViz2 (opsional, default aktif)
    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_dir, 'launch', 'rviz.launch.py')
            ),
            condition=IfCondition(use_rviz),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'show_pointcloud': 'true',
                'zed_wrapper_v5': LaunchConfiguration('zed_wrapper_v5'),
            }.items(),
        )
    )

    return actions


def generate_launch_description():
    pkg_dir = get_package_share_directory('robot_patrol_nav')
    default_map = os.path.expanduser('~/Documents/robot_patrol/maps/campus_asli.yaml')
    default_db = os.path.expanduser('~/.ros/rtabmap_zed_stereo.db')
    default_graph = os.path.join(pkg_dir, 'config', 'campus_route.geojson')

    return LaunchDescription([
        DeclareLaunchArgument(
            'map',
            default_value=default_map,
            description='Path file peta 2D (.yaml) untuk nav2_map_server'
        ),
        DeclareLaunchArgument(
            'database_path',
            default_value=default_db,
            description='Path file database RTAB-Map (.db) untuk koreksi relokalisasi TF map->odom'
        ),
        DeclareLaunchArgument(
            'use_rtabmap_loc',
            default_value='true',
            description='Set true untuk relokalisasi visual RTAB-Map (map->odom), false untuk static TF map->odom (odometry saja)'
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Set false untuk robot real, true untuk simulasi Gazebo'
        ),
        DeclareLaunchArgument(
            'cpu_stereo',
            default_value='true',
            description='Set true di laptop tanpa GPU NVIDIA (memakai zed_open_capture_stereo + stereo_odometry + point_cloud_xyzrgb); false di Jetson (zed_wrapper)'
        ),
        DeclareLaunchArgument('resolution', default_value='VGA', description='Resolusi ZED UVC CPU: VGA, HD720, HD1080'),
        DeclareLaunchArgument('fps', default_value='15.0', description='Frame rate ZED UVC CPU (Hz)'),
        DeclareLaunchArgument('video_device', default_value='auto', description='Path /dev/videoX atau auto'),
        DeclareLaunchArgument('calib_file', default_value='', description='Path opsional file kalibrasi SNxxxx.conf'),
        DeclareLaunchArgument('synthetic_test', default_value='false', description='Set true untuk uji pipeline tanpa kamera fisik'),
        DeclareLaunchArgument('handheld', default_value='false', description='Set true untuk uji pegang kamera di tangan tanpa STM32/base.launch.py'),
        DeclareLaunchArgument('use_razor_imu', default_value='true', description='Gunakan /stm32/imu/data BNO08x di EKF'),
        DeclareLaunchArgument('use_static_tf', default_value='false', description='Set true hanya jika base.launch.py tidak menjalankan robot_state_publisher'),
        DeclareLaunchArgument('zed_wrapper_v5', default_value='true', description='Format topik zed-ros2-wrapper v5.1+ jika cpu_stereo:=false'),
        DeclareLaunchArgument('autostart', default_value='true', description='Otomatis aktifkan lifecycle Nav2 & map_server'),
        DeclareLaunchArgument('use_route_server', default_value='false', description='Aktifkan Route Server hanya jika sudah punya graf .geojson sesuai map'),
        DeclareLaunchArgument('route_graph', default_value=default_graph, description='Path graf rute .geojson opsional'),
        DeclareLaunchArgument('use_rviz', default_value='true', description='Buka RViz2 otomatis'),
        OpaqueFunction(function=_build_nav2_2d_nodes),
    ])
