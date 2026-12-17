import os
import tempfile
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_rviz(context, *args, **kwargs):
    pkg_dir = get_package_share_directory('robot_patrol_nav')
    use_sim_time = LaunchConfiguration('use_sim_time')
    is_sim = use_sim_time.perform(context).lower() == 'true'
    show_camera = LaunchConfiguration('show_camera').perform(context).lower() == 'true'
    show_depth = LaunchConfiguration('show_depth').perform(context).lower() == 'true'
    show_pointcloud = LaunchConfiguration('show_pointcloud').perform(context).lower() == 'true'
    zed_v5 = LaunchConfiguration('zed_wrapper_v5').perform(context).lower() == 'true'

    base_rviz_config = os.path.join(pkg_dir, 'rviz', 'patrol_nav.rviz')

    with open(base_rviz_config, 'r', encoding='utf-8') as f:
        rviz_data = yaml.safe_load(f)

    rgb_topic = (
        '/zed/zed_node/rgb/color/rect/image'
        if (not is_sim and zed_v5)
        else '/zed/zed_node/rgb/image_rect_color'
    )

    displays = rviz_data.get('Visualization Manager', {}).get('Displays', [])
    for disp in displays:
        name = disp.get('Name', '')
        if name == 'ZED RGB Camera':
            disp['Enabled'] = show_camera
            disp['Value'] = show_camera
            if isinstance(disp.get('Topic'), dict):
                disp['Topic']['Value'] = rgb_topic
        elif name == 'ZED Depth Camera':
            depth_on = show_camera and show_depth
            disp['Enabled'] = depth_on
            disp['Value'] = depth_on
        elif name == 'ZED PointCloud':
            disp['Enabled'] = show_pointcloud
            disp['Value'] = show_pointcloud

    tmp_file = tempfile.NamedTemporaryFile(
        mode='w', suffix='.rviz', prefix='robot_patrol_', delete=False, encoding='utf-8'
    )
    yaml.safe_dump(rviz_data, tmp_file, sort_keys=False)
    tmp_file.close()

    return [
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', tmp_file.name],
            parameters=[{'use_sim_time': use_sim_time}],
        )
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Set true untuk simulasi Gazebo, false untuk robot real'
        ),
        DeclareLaunchArgument(
            'show_camera',
            default_value='false',
            description='Set true untuk menampilkan panel visual kamera RGB ZED 2i di RViz2'
        ),
        DeclareLaunchArgument(
            'show_depth',
            default_value='false',
            description='Set true bersama show_camera:=true untuk menampilkan juga gambar Depth ZED 2i'
        ),
        DeclareLaunchArgument(
            'show_pointcloud',
            default_value='true',
            description='Set false untuk mematikan PointCloud2 ZED agar RViz lebih ringan'
        ),
        DeclareLaunchArgument(
            'zed_wrapper_v5',
            default_value='true',
            description='Di robot real, set true untuk topik zed-ros2-wrapper v5.1+ (rgb/color/rect/image), false untuk v4'
        ),
        OpaqueFunction(function=_launch_rviz),
    ])
