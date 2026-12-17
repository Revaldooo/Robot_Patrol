#!/usr/bin/env python3
"""GUI sederhana untuk kontrol patroli 3 Pos (Pos 1, Pos 2, Pos 3, Home, Start Patrol, Stop).

Jalankan bersama stack Nav2 (navigation.launch.py):
  ros2 run robot_patrol_nav patrol_gui.py --ros-args -p use_sim_time:=true
"""

import math
import os
import queue
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk
import yaml

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PointStamped, PoseStamped, Twist
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
import rclpy
from tf2_ros import Buffer, TransformListener


def default_poses_file() -> str:
    try:
        pkg_dir = get_package_share_directory('robot_patrol_nav')
        path = os.path.join(pkg_dir, 'config', 'patrol_poses.yaml')
        if os.path.exists(path):
            return path
    except Exception:
        pass
    return os.path.normpath(
        os.path.join(os.path.dirname(__file__), '../config/patrol_poses.yaml')
    )


def load_patrol_config(path: str) -> dict:
    with open(path, 'r', encoding='utf-8') as f:
        return yaml.safe_load(f)


def save_patrol_config(path: str, data: dict) -> None:
    real_path = os.path.realpath(path)
    with open(real_path, 'w', encoding='utf-8') as f:
        yaml.safe_dump(data, f, sort_keys=False)


def yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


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


class PatrolWorker:
    """Thread ROS 2 terpisah agar BasicNavigator tidak bentrok dengan mainloop Tkinter."""

    def __init__(self, poses_path: str):
        self.poses_path = poses_path
        self.cmd_queue: queue.Queue = queue.Queue()
        self.stop_event = threading.Event()
        self.shutdown_event = threading.Event()

        self._lock = threading.Lock()
        self.state = {
            'nav2_ready': False,
            'status': 'Menunggu Nav2 aktif...',
            'active_target': '-',
            'distance_remaining': None,
            'cycle': 0,
            'robot_pose': None,      # (x, y, yaw)
            'clicked_point': None,   # (x, y) dari RViz Publish Point
            'busy': False,
        }

        self._navigator = None
        self._cmd_pub = None
        self._tf_buffer = None
        self._tf_listener = None
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _update_state(self, **kwargs):
        with self._lock:
            self.state.update(kwargs)

    def get_snapshot(self) -> dict:
        with self._lock:
            return dict(self.state)

    def send_command(self, action: str, payload=None):
        if action in ('STOP', 'GOTO_POS', 'GOTO_HOME', 'START_PATROL'):
            self.stop_event.set()
            # Bersihkan antrean lama agar perintah terbaru langsung diproses
            while not self.cmd_queue.empty():
                try:
                    self.cmd_queue.get_nowait()
                except queue.Empty:
                    break
        self.cmd_queue.put((action, payload))

    def shutdown(self):
        self.stop_event.set()
        self.shutdown_event.set()
        self.cmd_queue.put(('EXIT', None))
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass

    def _clicked_cb(self, msg: PointStamped):
        self._update_state(clicked_point=(round(msg.point.x, 2), round(msg.point.y, 2)))

    def _poll_robot_pose(self):
        if self._tf_buffer is None:
            return
        try:
            tf = self._tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            t = tf.transform.translation
            yaw = yaw_from_quat(tf.transform.rotation)
            self._update_state(robot_pose=(round(t.x, 2), round(t.y, 2), round(yaw, 2)))
        except Exception:
            pass

    def _publish_zero_vel(self):
        if self._cmd_pub is not None:
            zero = Twist()
            for _ in range(3):
                self._cmd_pub.publish(zero)

    def _navigate_single(self, label: str, x: float, y: float, yaw: float) -> str:
        """Jalankan goToPose ke 1 target. Mengembalikan 'SUCCEEDED', 'STOPPED', atau 'FAILED'."""
        self.stop_event.clear()
        goal = make_pose(self._navigator, x, y, yaw)
        self._update_state(
            busy=True,
            active_target=label,
            status=f'Menuju {label} ({x:.1f}, {y:.1f})...',
            distance_remaining=None,
        )
        self._navigator.goToPose(goal)

        while rclpy.ok() and not self.shutdown_event.is_set():
            if self.stop_event.is_set():
                try:
                    self._navigator.cancelTask()
                except Exception:
                    pass
                self._publish_zero_vel()
                self._update_state(
                    busy=False,
                    status='Dihentikan oleh operator (STOP)',
                    distance_remaining=None,
                )
                return 'STOPPED'

            if self._navigator.isTaskComplete():
                break

            fb = self._navigator.getFeedback()
            if fb is not None:
                self._update_state(distance_remaining=float(fb.distance_remaining))
            self._poll_robot_pose()
            rclpy.spin_once(self._navigator, timeout_sec=0.05)

        if self.shutdown_event.is_set() or not rclpy.ok():
            return 'STOPPED'

        res = self._navigator.getResult()
        if res == TaskResult.SUCCEEDED:
            self._update_state(
                busy=False,
                status=f'Tiba di {label}',
                distance_remaining=0.0,
            )
            return 'SUCCEEDED'
        if res == TaskResult.CANCELED:
            self._update_state(busy=False, status=f'{label} dibatalkan', distance_remaining=None)
            return 'STOPPED'

        self._update_state(busy=False, status=f'Gagal mencapai {label}', distance_remaining=None)
        return 'FAILED'

    def _run_patrol_sequence(self, poses_list: list, home_cfg: dict, loop_forever: bool, return_home: bool):
        cycle = 1
        while rclpy.ok() and not self.shutdown_event.is_set():
            self._update_state(cycle=cycle)
            for p in poses_list:
                if self.stop_event.is_set() or self.shutdown_event.is_set():
                    return
                label = p.get('name', f"Pos {p.get('id', '?')}")
                res = self._navigate_single(label, p['x'], p['y'], p['yaw'])
                if res == 'STOPPED':
                    return

                dwell = float(p.get('dwell_sec', 3.0))
                if res == 'SUCCEEDED' and dwell > 0.0:
                    end_t = time.monotonic() + dwell
                    while time.monotonic() < end_t:
                        if self.stop_event.is_set() or self.shutdown_event.is_set():
                            self._publish_zero_vel()
                            self._update_state(busy=False, status='Dihentikan oleh operator (STOP)')
                            return
                        rem = max(0.0, end_t - time.monotonic())
                        self._update_state(
                            busy=True,
                            status=f'Standby di {label} ({rem:.1f} dtk lagi)...',
                        )
                        self._poll_robot_pose()
                        rclpy.spin_once(self._navigator, timeout_sec=0.05)
                        time.sleep(0.05)

            if not loop_forever:
                break
            cycle += 1

        if return_home and not self.stop_event.is_set() and not self.shutdown_event.is_set():
            self._navigate_single(
                home_cfg.get('name', 'Home'),
                home_cfg['x'],
                home_cfg['y'],
                home_cfg['yaw'],
            )
        self._update_state(busy=False, active_target='-', status='Patroli selesai (IDLE)')

    def _run(self):
        rclpy.init()
        self._navigator = BasicNavigator()
        self._cmd_pub = self._navigator.create_publisher(Twist, '/cmd_vel', 10)
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self._navigator)
        self._navigator.create_subscription(PointStamped, '/clicked_point', self._clicked_cb, 10)

        try:
            self._navigator.waitUntilNav2Active(localizer='bt_navigator')
        except Exception:
            return

        if self.shutdown_event.is_set():
            return

        self._update_state(nav2_ready=True, status='Nav2 SIAP - Pilih Pos atau tekan START PATROL')

        while rclpy.ok() and not self.shutdown_event.is_set():
            self._poll_robot_pose()
            rclpy.spin_once(self._navigator, timeout_sec=0.05)
            try:
                action, payload = self.cmd_queue.get(timeout=0.05)
            except queue.Empty:
                continue

            if action == 'EXIT':
                break
            if action == 'STOP':
                self.stop_event.clear()
                try:
                    self._navigator.cancelTask()
                except Exception:
                    pass
                self._publish_zero_vel()
                self._update_state(busy=False, active_target='-', status='STOP - Robot berhenti (IDLE)')
            elif action == 'GOTO_POS':
                p = payload
                label = p.get('name', f"Pos {p.get('id', '?')}")
                self._navigate_single(label, p['x'], p['y'], p['yaw'])
            elif action == 'GOTO_HOME':
                h = payload
                self._navigate_single(h.get('name', 'Home'), h['x'], h['y'], h['yaw'])
            elif action == 'START_PATROL':
                poses_list, home_cfg, loop_forever, return_home = payload
                self.stop_event.clear()
                self._run_patrol_sequence(poses_list, home_cfg, loop_forever, return_home)


class PatrolGuiApp:
    """Antarmuka Tkinter sederhana untuk mengendalikan patroli 3 Pos."""

    def __init__(self, root: tk.Tk, poses_path: str):
        self.root = root
        self.poses_path = poses_path
        self.config_data = load_patrol_config(poses_path)
        self.worker = PatrolWorker(poses_path)

        self.root.title('Robot Patrol Control (3 Pos)')
        self.root.geometry('520x590')
        self.root.resizable(False, False)

        self._pos_vars = []  # [(x_var, y_var, yaw_var, dwell_var), ...]
        self._loop_var = tk.BooleanVar(value=True)
        self._return_home_var = tk.BooleanVar(value=False)

        self._build_ui()
        self.root.protocol('WM_DELETE_WINDOW', self._on_close)
        self.root.after(120, self._refresh_ui)

    def _build_ui(self):
        pad = {'padx': 10, 'pady': 6}

        # Header Status
        status_frame = ttk.LabelFrame(self.root, text='Status Robot & Navigasi', padding=10)
        status_frame.pack(fill='x', **pad)

        self.lbl_nav2 = tk.Label(
            status_frame, text='Nav2: Menunggu aktif...', fg='#b45309', font=('Sans', 10, 'bold')
        )
        self.lbl_nav2.pack(anchor='w')

        self.lbl_status = tk.Label(
            status_frame, text='Status: Inisialisasi...', fg='#111827', font=('Sans', 10)
        )
        self.lbl_status.pack(anchor='w', pady=(2, 0))

        self.lbl_dist = tk.Label(status_frame, text='Sisa jarak: -', font=('Sans', 9))
        self.lbl_dist.pack(anchor='w')

        self.lbl_pose = tk.Label(status_frame, text='Posisi (map): belum terbaca', font=('Sans', 9))
        self.lbl_pose.pack(anchor='w')

        self.lbl_clicked = tk.Label(
            status_frame, text='Klik terakhir di RViz (/clicked_point): -', fg='#4b5563', font=('Sans', 8)
        )
        self.lbl_clicked.pack(anchor='w')

        # Kontrol Utama: START PATROL & STOP
        ctrl_frame = ttk.LabelFrame(self.root, text='Kontrol Patroli Otomatis', padding=10)
        ctrl_frame.pack(fill='x', **pad)

        btn_row = tk.Frame(ctrl_frame)
        btn_row.pack(fill='x')

        self.btn_start = tk.Button(
            btn_row,
            text='START PATROL (Pos 1 → 2 → 3)',
            bg='#16a34a',
            fg='white',
            activebackground='#15803d',
            font=('Sans', 10, 'bold'),
            height=2,
            command=self._on_start_patrol,
        )
        self.btn_start.pack(side='left', expand=True, fill='x', padx=(0, 5))

        self.btn_stop = tk.Button(
            btn_row,
            text='STOP',
            bg='#dc2626',
            fg='white',
            activebackground='#b91c1c',
            font=('Sans', 11, 'bold'),
            height=2,
            width=12,
            command=self._on_stop,
        )
        self.btn_stop.pack(side='right', padx=(5, 0))

        opt_row = tk.Frame(ctrl_frame)
        opt_row.pack(fill='x', pady=(6, 0))
        ttk.Checkbutton(opt_row, text='Loop patroli terus-menerus', variable=self._loop_var).pack(
            side='left', padx=(0, 12)
        )
        ttk.Checkbutton(
            opt_row, text='Pulang ke Home setelah 1 putaran', variable=self._return_home_var
        ).pack(side='left')

        # Tombol Tujuan Langsung (Pos 1, Pos 2, Pos 3, Home)
        nav_frame = ttk.LabelFrame(self.root, text='Kirim Tujuan Langsung', padding=10)
        nav_frame.pack(fill='x', **pad)

        grid_btns = tk.Frame(nav_frame)
        grid_btns.pack(fill='x')
        for idx, p in enumerate(self.config_data['poses']):
            b = tk.Button(
                grid_btns,
                text=f"Ke Pos {p['id']}",
                bg='#2563eb',
                fg='white',
                activebackground='#1d4ed8',
                font=('Sans', 10, 'bold'),
                height=2,
                command=lambda i=idx: self._on_goto_pos(i),
            )
            b.pack(side='left', expand=True, fill='x', padx=3)

        b_home = tk.Button(
            grid_btns,
            text='Ke Home',
            bg='#475569',
            fg='white',
            activebackground='#334155',
            font=('Sans', 10, 'bold'),
            height=2,
            command=self._on_goto_home,
        )
        b_home.pack(side='left', expand=True, fill='x', padx=3)

        # Pengaturan Koordinat 3 Pos
        cfg_frame = ttk.LabelFrame(self.root, text='Koordinat Pos (frame map) & Rekam Cepat', padding=10)
        cfg_frame.pack(fill='x', **pad)

        hdr = tk.Frame(cfg_frame)
        hdr.pack(fill='x')
        for txt, w in [('Pos', 7), ('X (m)', 8), ('Y (m)', 8), ('Yaw', 7), ('Jeda(s)', 7), ('Rekam Posisi', 20)]:
            tk.Label(hdr, text=txt, width=w, font=('Sans', 8, 'bold')).pack(side='left', padx=2)

        for idx, p in enumerate(self.config_data['poses']):
            row = tk.Frame(cfg_frame)
            row.pack(fill='x', pady=2)
            tk.Label(row, text=f"Pos {p['id']}", width=7, anchor='w', font=('Sans', 9, 'bold')).pack(
                side='left', padx=2
            )
            xv = tk.StringVar(value=f"{p['x']:.2f}")
            yv = tk.StringVar(value=f"{p['y']:.2f}")
            yv_aw = tk.StringVar(value=f"{p['yaw']:.2f}")
            dv = tk.StringVar(value=f"{p.get('dwell_sec', 5.0):.1f}")
            self._pos_vars.append((xv, yv, yv_aw, dv))

            ttk.Entry(row, textvariable=xv, width=8).pack(side='left', padx=2)
            ttk.Entry(row, textvariable=yv, width=8).pack(side='left', padx=2)
            ttk.Entry(row, textvariable=yv_aw, width=7).pack(side='left', padx=2)
            ttk.Entry(row, textvariable=dv, width=7).pack(side='left', padx=2)
            ttk.Button(
                row, text='Dari Robot', width=10, command=lambda i=idx: self._fill_from_robot(i)
            ).pack(side='left', padx=2)
            ttk.Button(
                row, text='Dari Klik', width=8, command=lambda i=idx: self._fill_from_click(i)
            ).pack(side='left', padx=2)

        ttk.Button(cfg_frame, text='Simpan Koordinat ke patrol_poses.yaml', command=self._save_yaml).pack(
            anchor='e', pady=(8, 0)
        )

    def _read_poses_from_ui(self):
        out = []
        for idx, p in enumerate(self.config_data['poses']):
            xv, yv, yw, dv = self._pos_vars[idx]
            item = dict(p)
            item['x'] = float(xv.get())
            item['y'] = float(yv.get())
            item['yaw'] = float(yw.get())
            item['dwell_sec'] = float(dv.get())
            out.append(item)
        return out

    def _on_goto_pos(self, idx: int):
        try:
            poses = self._read_poses_from_ui()
        except ValueError:
            messagebox.showerror('Input Salah', 'Pastikan X, Y, Yaw, dan Jeda berupa angka.')
            return
        self.worker.send_command('GOTO_POS', poses[idx])

    def _on_goto_home(self):
        self.worker.send_command('GOTO_HOME', self.config_data['home'])

    def _on_start_patrol(self):
        try:
            poses = self._read_poses_from_ui()
        except ValueError:
            messagebox.showerror('Input Salah', 'Pastikan X, Y, Yaw, dan Jeda berupa angka.')
            return
        self.worker.send_command(
            'START_PATROL',
            (poses, self.config_data['home'], self._loop_var.get(), self._return_home_var.get()),
        )

    def _on_stop(self):
        self.worker.send_command('STOP')

    def _fill_from_robot(self, idx: int):
        snap = self.worker.get_snapshot()
        pose = snap.get('robot_pose')
        if pose is None:
            messagebox.showwarning('TF Belum Siap', 'Posisi robot (TF map -> base_link) belum terbaca.')
            return
        xv, yv, yw, _ = self._pos_vars[idx]
        xv.set(f'{pose[0]:.2f}')
        yv.set(f'{pose[1]:.2f}')
        yw.set(f'{pose[2]:.2f}')

    def _fill_from_click(self, idx: int):
        snap = self.worker.get_snapshot()
        pt = snap.get('clicked_point')
        if pt is None:
            messagebox.showwarning(
                'Belum Ada Klik', 'Gunakan tool "Publish Point" di RViz2 terlebih dahulu.'
            )
            return
        xv, yv, _, _ = self._pos_vars[idx]
        xv.set(f'{pt[0]:.2f}')
        yv.set(f'{pt[1]:.2f}')

    def _save_yaml(self):
        try:
            poses = self._read_poses_from_ui()
            self.config_data['poses'] = poses
            save_patrol_config(self.poses_path, self.config_data)
            messagebox.showinfo('Tersimpan', f'Koordinat 3 Pos berhasil disimpan ke:\n{self.poses_path}')
        except Exception as exc:
            messagebox.showerror('Gagal Simpan', str(exc))

    def _refresh_ui(self):
        snap = self.worker.get_snapshot()
        if snap['nav2_ready']:
            self.lbl_nav2.config(text='Nav2: AKTIF & SIAP', fg='#15803d')
        else:
            self.lbl_nav2.config(text='Nav2: Menunggu aktif...', fg='#b45309')

        cyc = snap['cycle']
        cyc_str = f' (Putaran {cyc})' if cyc > 0 else ''
        self.lbl_status.config(text=f"Status: {snap['status']}{cyc_str}")

        dist = snap['distance_remaining']
        self.lbl_dist.config(
            text=f'Sisa jarak: {dist:.2f} m' if dist is not None else 'Sisa jarak: -'
        )

        rp = snap['robot_pose']
        self.lbl_pose.config(
            text=f'Posisi (map): x={rp[0]:.2f}, y={rp[1]:.2f}, yaw={rp[2]:.2f} rad'
            if rp is not None
            else 'Posisi (map): belum terbaca'
        )

        cp = snap['clicked_point']
        self.lbl_clicked.config(
            text=f'Klik terakhir di RViz (/clicked_point): x={cp[0]:.2f}, y={cp[1]:.2f}'
            if cp is not None
            else 'Klik terakhir di RViz (/clicked_point): -'
        )

        self.root.after(120, self._refresh_ui)

    def _on_close(self):
        self.worker.shutdown()
        self.root.destroy()


def main():
    poses_path = default_poses_file()
    root = tk.Tk()
    PatrolGuiApp(root, poses_path)
    root.mainloop()


if __name__ == '__main__':
    main()
