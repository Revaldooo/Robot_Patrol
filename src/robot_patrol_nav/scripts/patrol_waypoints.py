#!/usr/bin/env python3
"""Script patroli otomatis untuk robot patroli kampus.

- Mode default (use_route=True): Memanggil NavigateToPose ke masing-masing Pos
  sehingga Nav2 Route Server (campus_route.geojson) mengarahkan robot menempel di
  pinggir trotoar dan hanya menyeberang tegak lurus di titik penyeberangan.
- Mode use_route=False: Memakai goThroughPoses melalui daftar via-points.
"""

import math
import time
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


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

    # Koordinat Pos patroli dalam frame `map` (relatif terhadap titik start depan BNI).
    # Sesuaikan koordinat (x, y, yaw_rad) dengan titik di peta kampus hasil mapping kamu.
    patrol_legs = [
        (
            'Pos 1 (Depan Gedung Utama - Tengah Plaza)',
            [
                (44.0, 4.0, -0.3),
                (67.0, 2.0, 1.57),
                (87.0, 11.0, 1.57),
            ],
        ),
        (
            'Pos 2 (Kembali ke Gerbang Depan BNI)',
            [
                (65.0, 38.0, 3.14),
                (44.0, 12.0, 3.14),
                (2.0, 1.0, 3.14),
            ],
        ),
    ]

    cycle = 1
    try:
        while rclpy.ok():
            print(f'\n=== Putaran Patroli ke-{cycle} ===')
            for leg_name, points in patrol_legs:
                if not run_goal(navigator, leg_name, points, use_route=use_route, pause_sec=2.0):
                    return
            cycle += 1
    except KeyboardInterrupt:
        print('\n[Patrol] Dihentikan oleh pengguna.')
        navigator.cancelTask()
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
