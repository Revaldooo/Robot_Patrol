import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _build_zed_direct_nodes(context, *args, **kwargs):
    pkg_dir = get_package_share_directory('robot_patrol_nav')
    zed_params = os.path.join(pkg_dir, 'config', 'zed2i_standalone_params.yaml')
    rtabmap_params = os.path.join(pkg_dir, 'config', 'rtabmap_params.yaml')
    rviz_config = os.path.join(pkg_dir, 'rviz', 'patrol_nav.rviz')

    handheld = LaunchConfiguration('handheld').perform(context).lower() == 'true'
    zed_v5 = LaunchConfiguration('zed_wrapper_v5').perform(context).lower() == 'true'
    use_viz = LaunchConfiguration('use_viz')
    use_rviz = LaunchConfiguration('use_rviz')
    database_path = LaunchConfiguration('database_path')
    camera_name = LaunchConfiguration('camera_name').perform(context)

    ns = f'/{camera_name}/zed_node'
    if zed_v5:
        # Standar zed-ros2-wrapper v5.1+ (ROS 2 Jazzy)
        rgb_topic = f'{ns}/rgb/color/rect/image'
        info_topic = f'{ns}/rgb/color/rect/camera_info'
    else:
        # Standar zed-ros2-wrapper v4.x lama
        rgb_topic = f'{ns}/rgb/image_rect_color'
        info_topic = f'{ns}/rgb/camera_info'

    remappings = [
        ('rgb/image', rgb_topic),
        ('rgb/camera_info', info_topic),
        ('depth/image', f'{ns}/depth/depth_registered'),
        ('odom', f'{ns}/odom'),
    ]

    rtabmap_overrides = {
        'use_sim_time': False,
        'frame_id': f'{camera_name}_camera_link',
        'odom_frame_id': 'odom',
        'map_frame_id': 'map',
        'database_path': database_path,
        'Mem/IncrementalMemory': 'true',
        'Mem/InitWMWithAllNodes': 'false',
    }

    if handheld:
        # Mode pegang tangan: bebaskan 6DoF (z, roll, pitch) & aktifkan segmentasi normal lantai
        rtabmap_overrides['Reg/Force3DoF'] = 'false'
        rtabmap_overrides['Optimizer/GravitySigma'] = '0.3'
        rtabmap_overrides['Grid/NormalsSegmentation'] = 'true'
        rtabmap_overrides['Grid/MaxGroundAngle'] = '45'
        rtabmap_overrides['Grid/FootprintLength'] = '0.0'
        rtabmap_overrides['Grid/FootprintWidth'] = '0.0'
        rtabmap_overrides['Grid/FootprintHeight'] = '0.0'
    else:
        # Mode terpasang datar di sasis/troli (tanpa STM32)
        rtabmap_overrides['Reg/Force3DoF'] = 'true'
        rtabmap_overrides['Optimizer/GravitySigma'] = '0'

    actions = []

    try:
        zed_wrapper_dir = get_package_share_directory('zed_wrapper')
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(zed_wrapper_dir, 'launch', 'zed_camera.launch.py')
                ),
                launch_arguments={
                    'camera_model': 'zed2i',
                    'camera_name': camera_name,
                    'publish_urdf': 'true',
                    'ros_params_override_path': zed_params,
                }.items(),
            )
        )
    except Exception:
        actions.append(
            LogInfo(
                msg='[ERROR] Paket zed_wrapper belum terinstall! '
                    'Install Stereolabs ZED SDK & build zed-ros2-wrapper terlebih dahulu (lihat README.md).'
            )
        )

    actions.extend([
        LogInfo(
            msg=f'[zed_direct_mapping] Mode={"HANDHELD (6DoF)" if handheld else "DATAR (3DoF)"}, '
                f'RGB={rgb_topic}, Depth={ns}/depth/depth_registered, Odom={ns}/odom'
        ),
        Node(
            package='rtabmap_slam',
            executable='rtabmap',
            name='rtabmap',
            output='screen',
            parameters=[rtabmap_params, rtabmap_overrides],
            remappings=remappings,
            arguments=['--delete_db_on_start'],
        ),
        Node(
            package='rtabmap_viz',
            executable='rtabmap_viz',
            name='rtabmap_viz',
            output='screen',
            condition=IfCondition(use_viz),
            parameters=[rtabmap_params, rtabmap_overrides],
            remappings=remappings,
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            condition=IfCondition(use_rviz),
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': False}],
        ),
    ])
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'handheld',
            default_value='true',
            description='Set true saat ZED 2i dipegang tangan (6DoF), false jika dipasang datar di robot/troli'
        ),
        DeclareLaunchArgument(
            'zed_wrapper_v5',
            default_value='true',
            description='Set true untuk zed-ros2-wrapper v5.1+ (ROS 2 Jazzy: rgb/color/rect/image), false untuk v4 lama'
        ),
        DeclareLaunchArgument(
            'camera_name',
            default_value='zed',
            description='Namespace kamera ZED 2i'
        ),
        DeclareLaunchArgument(
            'database_path',
            default_value=os.path.expanduser('~/.ros/rtabmap_zed_direct.db'),
            description='Lokasi penyimpanan file database hasil uji mapping ZED 2i langsung'
        ),
        DeclareLaunchArgument(
            'use_viz',
            default_value='false',
            description='Buka GUI rtabmap_viz (3D preview langsung)'
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='false',
            description='Buka RViz2 bersamaan (set false jika ingin membuka RViz2 terpisah atau headless)'
        ),
        OpaqueFunction(function=_build_zed_direct_nodes),
    ])
