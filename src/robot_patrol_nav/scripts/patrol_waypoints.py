#!/usr/bin/env python3
"""Script patroli otomatis untuk robot patroli kampus.

- Mode default (use_route=True): Memanggil NavigateToPose ke masing-masing Pos
  sehingga Nav2 Route Server (campus_route.geojson) mengarahkan robot menempel di
  pinggir trotoar dan hanya menyeberang tegak lurus di titik penyeberangan.
- Mode use_route=False: Memakai goThroughPoses melalui daftar via-points.
"""

import math
import os
import time
import yaml
from ament_index_python.packages import get_package_share_directory
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


def _load_default_legs():
    try:
        pkg_dir = get_package_share_directory('robot_patrol_nav')
        cfg_path = os.path.join(pkg_dir, 'config', 'patrol_poses.yaml')
    except Exception:
        cfg_path = os.path.normpath(os.path.join(os.path.dirname(__file__), '../config/patrol_poses.yaml'))

    with open(cfg_path, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f)

    legs = []
    for p in data.get('poses', []):
        legs.append((
            p.get('name', f"Pos {p.get('id', '?')}"),
            [(float(p['x']), float(p['y']), float(p['yaw']))],
            float(p.get('dwell_sec', 5.0)),
        ))
    return legs


def make_pose(navigator: BasicNavigator, x: float, y: float, yaw_rad: float) -> PoseStamped:
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.position.z = 0.0
    pose.pose.orientation.z = math.sin(yaw_rad / 2.0)
    pose.pose.orientation.w = math.cos(yaw_rad / 2.0)
    return pose


def run_goal(navigator: BasicNavigator, label: str, points: list, use_route: bool, pause_sec: float = 2.0) -> bool:
    if use_route:
        tx, ty, tyaw = points[-1]
        goal = make_pose(navigator, tx, ty, tyaw)
        print(f'[Patrol] Menuju {label} via Route Server ({tx:.1f}, {ty:.1f})...')
        navigator.goToPose(goal)
    else:
        poses = [make_pose(navigator, x, y, yaw) for (x, y, yaw) in points]
        print(f'[Patrol] Menuju {label} ({len(poses)} titik via goThroughPoses)...')
        navigator.goThroughPoses(poses)

    while not navigator.isTaskComplete():
        feedback = navigator.getFeedback()
        if feedback:
            print(
                f'[Patrol] {label} | Sisa jarak: {feedback.distance_remaining:.2f} m',
                end='\r'
            )
        rclpy.spin_once(navigator, timeout_sec=0.5)

    result = navigator.getResult()
    if result == TaskResult.SUCCEEDED:
        print(f'\n[Patrol] Tiba di {label}! Berhenti {pause_sec:.1f} detik...')
        time.sleep(pause_sec)
        return True
    if result == TaskResult.CANCELED:
        print(f'\n[Patrol] {label} dibatalkan.')
        return False

    print(f'\n[Patrol] Gagal mencapai {label}, lanjut ke Pos berikutnya...')
    return True


def main():
    rclpy.init()
    navigator = BasicNavigator()
    navigator.declare_parameter('use_route', True)
    use_route = bool(navigator.get_parameter('use_route').value)

    print('[Patrol] Menunggu Nav2 aktif...')
    navigator.waitUntilNav2Active(localizer='bt_navigator')
    print(f'[Patrol] Nav2 aktif! Mode Route Server: {use_route}')

    # Baca koordinat 3 Pos patroli dari config/patrol_poses.yaml
    patrol_legs = _load_default_legs()

    cycle = 1
    try:
        while rclpy.ok():
            print(f'\n=== Putaran Patroli ke-{cycle} ===')
            for leg_name, points, dwell_sec in patrol_legs:
                if not run_goal(navigator, leg_name, points, use_route=use_route, pause_sec=dwell_sec):
                    return
            cycle += 1
    except KeyboardInterrupt:
        print('\n[Patrol] Dihentikan oleh pengguna.')
        navigator.cancelTask()
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
