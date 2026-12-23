import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _build_stereo_mapping(context, *args, **kwargs):
    cam_name = LaunchConfiguration('camera_name').perform(context)
    resolution = LaunchConfiguration('resolution').perform(context)
    fps = float(LaunchConfiguration('fps').perform(context))
    video_dev = LaunchConfiguration('video_device').perform(context)
    calib_file = LaunchConfiguration('calib_file').perform(context)
    handheld = LaunchConfiguration('handheld').perform(context).lower() == 'true'
    use_viz = LaunchConfiguration('use_viz')
    synthetic_test = LaunchConfiguration('synthetic_test').perform(context).lower() == 'true'
    database_path = LaunchConfiguration('database_path')

    ns = f'/{cam_name}/zed_node'
    stereo_remappings = [
        ('left/image_rect', f'{ns}/left/image_rect_color'),
        ('right/image_rect', f'{ns}/right/image_rect_color'),
        ('left/camera_info', f'{ns}/left/camera_info'),
        ('right/camera_info', f'{ns}/right/camera_info'),
        ('odom', '/odom'),
    ]

    odom_params = {
        'use_sim_time': False,
        'frame_id': f'{cam_name}_camera_link',
        'odom_frame_id': 'odom',
        'publish_tf': True,
        'approx_sync': False,
        'wait_for_transform': 0.2,
        'always_process_most_recent_frame': False,
        'qos': 1,
        'qos_camera_info': 1,
        'Odom/Strategy': '0',
        'Odom/ResetCountdown': '1',
        'Vis/FeatureType': '8',
        'Vis/MaxFeatures': '500',
        'Vis/MinInliers': '12',
        'Stereo/MaxDisparity': '128.0',
    }

    rtabmap_stereo_params = {
        'use_sim_time': False,
        'frame_id': f'{cam_name}_camera_link',
        'odom_frame_id': 'odom',
        'map_frame_id': 'map',
        'database_path': database_path,
        'subscribe_stereo': True,
        'subscribe_depth': False,
        'subscribe_rgb': False,
        'approx_sync': False,
        'latch': True,
        'qos_image': 1,
        'qos_camera_info': 1,
        'qos_odom': 1,
        'Mem/IncrementalMemory': 'true',
        'Mem/InitWMWithAllNodes': 'false',
        'Mem/ImagePreDecimation': '1',
        'Mem/ImagePostDecimation': '1',
        'Mem/RawDescriptorsKept': 'false',
        'Mem/NotLinkedNodesKept': 'false',
        'Mem/STMSize': '30',
        'Grid/3D': 'false',
        'Grid/Sensor': '1',
        'Grid/CellSize': '0.08',
        'Grid/RangeMin': '0.4',
        'Grid/RangeMax': '6.0',
        'Grid/RayTracing': 'true',
        'Grid/MaxObstacleHeight': '2.2',
        'Vis/MinInliers': '12',
        'Vis/MaxFeatures': '500',
        'Kp/MaxFeatures': '400',
        'Rtabmap/DetectionRate': '1.0',
        'RGBD/LinearUpdate': '0.40',
        'RGBD/AngularUpdate': '0.20',
        'RGBD/ProximityBySpace': 'true',
    }

    if handheld:
        rtabmap_stereo_params['Reg/Force3DoF'] = 'false'
        rtabmap_stereo_params['Optimizer/GravitySigma'] = '0'
        rtabmap_stereo_params['Grid/NormalsSegmentation'] = 'true'
        rtabmap_stereo_params['Grid/MaxGroundAngle'] = '45'
    else:
        rtabmap_stereo_params['Reg/Force3DoF'] = 'true'
        rtabmap_stereo_params['Optimizer/GravitySigma'] = '0'
        rtabmap_stereo_params['Grid/NormalsSegmentation'] = 'false'
        rtabmap_stereo_params['Grid/MinGroundHeight'] = '-0.30'
        rtabmap_stereo_params['Grid/MaxGroundHeight'] = '-0.05'

    return [
        LogInfo(
            msg=f'[zed_stereo_cpu_mapping] Mode CPU Stereo tanpa NVIDIA GPU | '
                f'res={resolution}@{fps:.0f}Hz, handheld={handheld}, synthetic={synthetic_test}'
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_to_zed_cam_tf',
            arguments=[
                '--x', '0.0', '--y', '0.0', '--z', '0.0',
                '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
                '--frame-id', 'base_link', '--child-frame-id', f'{cam_name}_camera_link',
            ],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='zed_cam_to_optical_tf',
            arguments=[
                '--x', '0.0', '--y', '0.0', '--z', '0.0',
                '--roll', f'{-math.pi / 2.0:.6f}', '--pitch', '0.0', '--yaw', f'{-math.pi / 2.0:.6f}',
                '--frame-id', f'{cam_name}_camera_link',
                '--child-frame-id', f'{cam_name}_left_camera_optical_frame',
            ],
        ),
        Node(
            package='robot_patrol_nav',
            executable='zed_open_capture_stereo.py',
            name='zed_open_capture_stereo',
            output='screen',
            parameters=[{
                'camera_name': cam_name,
                'resolution': resolution,
                'fps': fps,
                'video_device': video_dev,
                'calib_file': calib_file,
                'frame_id': f'{cam_name}_left_camera_optical_frame',
                'synthetic_test': synthetic_test,
            }],
        ),
        Node(
            package='rtabmap_odom',
            executable='stereo_odometry',
            name='stereo_odometry',
            output='screen',
            parameters=[odom_params],
            remappings=stereo_remappings,
        ),
        Node(
            package='rtabmap_slam',
            executable='rtabmap',
            name='rtabmap',
            output='screen',
            parameters=[rtabmap_stereo_params],
            remappings=stereo_remappings,
            arguments=['--delete_db_on_start'],
        ),
        Node(
            package='rtabmap_viz',
            executable='rtabmap_viz',
            name='rtabmap_viz',
            output='screen',
            condition=IfCondition(use_viz),
            parameters=[rtabmap_stereo_params],
            remappings=stereo_remappings,
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('camera_name', default_value='zed', description='Namespace kamera ZED 2i'),
        DeclareLaunchArgument('resolution', default_value='VGA', description='Resolusi UVC: VGA (672x376), HD720, HD1080'),
        DeclareLaunchArgument('fps', default_value='15.0', description='Frame rate kamera (Hz)'),
        DeclareLaunchArgument('video_device', default_value='auto', description='Path /dev/videoX atau auto'),
        DeclareLaunchArgument('calib_file', default_value='', description='Path opsional file SNxxxx.conf Stereolabs'),
        DeclareLaunchArgument('handheld', default_value='true', description='Mode pegang tangan 6DoF (true) atau datar (false)'),
        DeclareLaunchArgument('use_viz', default_value='true', description='Tampilkan jendela rtabmap_viz'),
        DeclareLaunchArgument('synthetic_test', default_value='false', description='Set true untuk uji pipeline tanpa kamera fisik'),
        DeclareLaunchArgument(
            'database_path',
            default_value=os.path.expanduser('~/.ros/rtabmap_zed_stereo.db'),
            description='Path simpan database hasil uji stereo CPU',
        ),
        OpaqueFunction(function=_build_stereo_mapping),
    ])
