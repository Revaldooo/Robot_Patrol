#!/usr/bin/env python3
"""Auto-mapper simulasi Gazebo mengikuti rute jalan kampus sekitar Gedung Utama.

Rute default:
  Start (34.5, 74.8) -> maju lurus ke selatan -> belok kiri di plaza Gedung Utama ->
  mengitari seluruh Gedung Utama (timur -> selatan -> barat -> kembali ke plaza) ->
  kembali ke utara melewati seberang start / BNI (23.7, 74.8) ->
  menutup loop kembali ke titik start (34.5, 74.8) untuk loop closure RTAB-Map.
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy


def yaw_from_quat(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(ang):
    return math.atan2(math.sin(ang), math.cos(ang))


def world_to_map(xw, yw, ox, oy, oyaw):
    dx = xw - ox
    dy = yw - oy
    c, s = math.cos(oyaw), math.sin(oyaw)
    return (dx * c + dy * s, -dx * s + dy * c)


def densify_polyline(pts, step=2.0):
    """Perhalus jarak antar titik jalur agar tracking belokan mulus."""
    if len(pts) < 2:
        return list(pts)
    out = [pts[0]]
    for i in range(len(pts) - 1):
        x1, y1 = pts[i]
        x2, y2 = pts[i + 1]
        d = math.hypot(x2 - x1, y2 - y1)
        if d < 0.05:
            continue
        n = max(1, int(math.ceil(d / step)))
        for k in range(1, n + 1):
            t = k / n
            out.append((x1 + t * (x2 - x1), y1 + t * (y2 - y1)))
    return out


# Titik jalur dalam koordinat world Gazebo (pusat jalan aspal yang bebas trotoar & tiang)
GEDUNG_UTAMA_LOOP_WORLD = [
    (34.5, 74.8),      # Start (seberang BNI)
    (31.5, 58.0),      # Jalan masuk lurus ke selatan
    (27.3, 30.6),      # Sudut kanan atas plaza Gedung Utama -> belok kiri (timur)
    (53.2, 9.5),       # Ujung timur plaza Gedung Utama
    (96.5, 9.35),      # Jalan timur utara Gedung Utama
    (100.02, 9.38),
    (132.9, 9.7),      # Simpang timur laut -> belok kanan (selatan)
    (132.7, 0.0),
    (132.6, -4.6),
    (133.3, -79.8),    # Sisi timur kompleks Gedung Utama
    (133.3, -83.6),
    (132.4, -87.3),
    (131.7, -90.8),
    (130.0, -95.5),
    (127.0, -99.5),    # Sudut tenggara -> belok kanan (barat)
    (122.3, -106.1),
    (117.8, -109.2),
    (113.2, -111.0),
    (105.2, -112.3),
    (-93.2, -111.9),   # Belakang (selatan) Gedung Utama -> sudut barat daya, belok kanan (utara)
    (-91.7, -37.7),    # Sisi barat Gedung Utama
    (-92.0, -18.6),
    (-92.4, -7.2),
    (-91.8, -5.4),
    (-90.4, -1.1),
    (-89.8, -0.3),
    (-87.4, 3.2),
    (-85.2, 5.7),
    (-82.1, 7.2),
    (-72.1, 10.3),     # Sudut barat laut -> belok kanan (timur)
    (-47.2, 9.9),
    (-41.5, 9.8),
    (-9.0, 9.5),       # Ujung barat plaza Gedung Utama -> serong kiri masuk jalur keluar utara
    (16.9, 30.6),      # Sudut kiri atas plaza Gedung Utama -> lurus ke utara
    (20.5, 58.0),
    (23.7, 74.8),      # Seberang titik start / arah BNI
]

CLOSE_LOOP_TAIL_WORLD = [
    (24.5, 91.0),      # Lanjut sedikit ke utara untuk putar balik via jalur penghubung
    (30.3, 86.7),
    (36.6, 88.8),      # Masuk kembali ke jalur awal (arah selatan)
    (34.6, 79.6),
    (34.5, 74.8),      # Kembali tepat di titik start (memicu loop closure RTAB-Map)
]


class AutoMapRoute(Node):
    """Pengemudi otomatis mengikuti jalur loop kampus dengan kecepatan stabil untuk RTAB-Map."""

    def __init__(self):
        super().__init__('auto_map_route')
        self.declare_parameter('origin_x', 34.5)
        self.declare_parameter('origin_y', 74.8)
        self.declare_parameter('origin_yaw', -1.72)
        self.declare_parameter('linear_speed', 0.85)
        self.declare_parameter('max_angular_speed', 0.85)
        self.declare_parameter('lookahead_dist', 1.5)
        self.declare_parameter('goal_tolerance', 0.8)
        self.declare_parameter('close_loop', True)
        self.declare_parameter('odom_topic', '/odometry/filtered')

        ox = float(self.get_parameter('origin_x').value)
        oy = float(self.get_parameter('origin_y').value)
        oyaw = float(self.get_parameter('origin_yaw').value)
        self._v_max = float(self.get_parameter('linear_speed').value)
        self._w_max = float(self.get_parameter('max_angular_speed').value)
        self._lookahead = float(self.get_parameter('lookahead_dist').value)
        self._goal_tol = float(self.get_parameter('goal_tolerance').value)
        close_loop = bool(self.get_parameter('close_loop').value)
        odom_topic = str(self.get_parameter('odom_topic').value)

        world_pts = list(GEDUNG_UTAMA_LOOP_WORLD)
        if close_loop:
            world_pts.extend(CLOSE_LOOP_TAIL_WORLD)

        map_pts = [world_to_map(xw, yw, ox, oy, oyaw) for xw, yw in world_pts]
        self._path = densify_polyline(map_pts, step=2.0)

        self._cum_dist = [0.0]
        for i in range(1, len(self._path)):
            dx = self._path[i][0] - self._path[i - 1][0]
            dy = self._path[i][1] - self._path[i - 1][1]
            self._cum_dist.append(self._cum_dist[-1] + math.hypot(dx, dy))
        self._total_dist = self._cum_dist[-1]

        self._pose = None  # (x, y, yaw)
        self._odom_sim_sec = 0.0
        self._progress_idx = 0
        self._done = False
        self._last_log_sec = 0.0
        self._last_progress_pose = None
        self._last_progress_sec = 0.0
        self._recover_until_sec = 0.0

        self._cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._odom_sub = self.create_subscription(Odometry, odom_topic, self._odom_cb, qos)
        self._timer = self.create_timer(0.05, self._control_loop)  # 20 Hz

        self.get_logger().info(
            f'AutoMapRoute siap: {len(self._path)} titik jalur (~{self._total_dist:.1f} m), '
            f'speed={self._v_max:.2f} m/s, close_loop={close_loop}. Menunggu {odom_topic}...'
        )

    def _odom_cb(self, msg: Odometry):
        p = msg.pose.pose.position
        yaw = yaw_from_quat(msg.pose.pose.orientation)
        self._pose = (p.x, p.y, yaw)
        self._odom_sim_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def stop_robot(self):
        self._cmd_pub.publish(Twist())

    def _control_loop(self):
        if self._done or self._pose is None:
            return

        rx, ry, ryaw = self._pose
        sim_sec = self._odom_sim_sec

        # Pantau apakah robot benar-benar bergerak (anti-macet / recovery otomatis)
        if self._last_progress_pose is None:
            self._last_progress_pose = (rx, ry, ryaw)
            self._last_progress_sec = sim_sec
        else:
            moved = math.hypot(rx - self._last_progress_pose[0], ry - self._last_progress_pose[1])
            turned = abs(normalize_angle(ryaw - self._last_progress_pose[2]))
            if moved >= 0.15 or turned >= 0.20:
                self._last_progress_pose = (rx, ry, ryaw)
                self._last_progress_sec = sim_sec
            elif sim_sec > self._recover_until_sec and (sim_sec - self._last_progress_sec) >= 5.0:
                self._recover_until_sec = sim_sec + 1.5
                self._last_progress_sec = sim_sec + 1.5
                self.get_logger().warn(
                    f'Robot tampak tertahan di ({rx:.2f}, {ry:.2f}), mundur pelan 1.5 dtk untuk koreksi...'
                )

        if sim_sec < self._recover_until_sec:
            cmd = Twist()
            cmd.linear.x = -0.35
            cmd.angular.z = 0.0
            self._cmd_pub.publish(cmd)
            return

        # Cari titik terdekat secara maju dengan jendela sempit (~8 m) agar tidak melompat ke jalur sebelah
        search_end = min(len(self._path), self._progress_idx + 4)
        best_i = self._progress_idx
        best_d = float('inf')
        for i in range(self._progress_idx, search_end):
            d = math.hypot(self._path[i][0] - rx, self._path[i][1] - ry)
            if d < best_d:
                best_d = d
                best_i = i
        self._progress_idx = best_i

        # Cek selesai di titik akhir
        gx, gy = self._path[-1]
        dist_to_goal = math.hypot(gx - rx, gy - ry)
        if self._progress_idx >= len(self._path) - 3 and dist_to_goal <= self._goal_tol:
            self.stop_robot()
            self._done = True
            self.get_logger().info(
                'SELESAI! Rute keliling Gedung Utama & kembali ke seberang start/BNI telah tuntas. '
                'Silakan tekan Ctrl+C pada terminal mapping.launch.py untuk menyimpan ~/.ros/rtabmap.db.'
            )
            return

        # Pilih titik target lookahead ke depan
        target_idx = self._progress_idx
        while target_idx < len(self._path) - 1:
            d = math.hypot(self._path[target_idx][0] - rx, self._path[target_idx][1] - ry)
            if d >= self._lookahead:
                break
            target_idx += 1

        tx, ty = self._path[target_idx]
        target_yaw = math.atan2(ty - ry, tx - rx)
        alpha = normalize_angle(target_yaw - ryaw)

        cmd = Twist()
        if abs(alpha) > 0.55:
            # Di tikungan tajam, putar di tempat dengan torsi cukup agar 4WD skid-steer tidak macet
            cmd.linear.x = 0.0
            w_raw = 1.4 * alpha
            if abs(w_raw) < 0.45:
                w_raw = 0.45 if alpha > 0.0 else -0.45
            cmd.angular.z = max(-self._w_max, min(self._w_max, w_raw))
        else:
            # Kurangi sedikit kecepatan saat berbelok supaya kamera tidak blur
            turn_factor = max(0.35, math.cos(alpha))
            slow_end = min(1.0, max(0.35, dist_to_goal / 3.0)) if self._progress_idx > len(self._path) - 10 else 1.0
            cmd.linear.x = self._v_max * turn_factor * slow_end
            cmd.angular.z = max(-self._w_max, min(self._w_max, 1.6 * alpha))

        self._cmd_pub.publish(cmd)

        now_sec = self.get_clock().now().nanoseconds * 1e-9
        if now_sec - self._last_log_sec >= 5.0:
            self._last_log_sec = now_sec
            traveled = self._cum_dist[self._progress_idx]
            pct = 100.0 * traveled / max(1e-3, self._total_dist)
            self.get_logger().info(
                f'Progress: {pct:5.1f}% ({traveled:5.1f}/{self._total_dist:.1f} m) | '
                f'pos=({rx:6.2f}, {ry:6.2f}) | v={cmd.linear.x:.2f} m/s, w={cmd.angular.z:.2f} rad/s'
            )


def main():
    rclpy.init()
    node = AutoMapRoute()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
