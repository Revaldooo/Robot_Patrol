#!/usr/bin/env python3
"""Joystick fisik teleop untuk Simulasi Gazebo & Robot Fisik STM32 -> /cmd_vel.

Membaca gamepad fisik langsung lewat `/dev/input/js0` (deteksi otomatis axis & tombol
melalui Linux ioctl JSIOCGAXMAP/JSIOCGBTNMAP) dan juga mendukung topik `/joy`
(`sensor_msgs/msg/Joy`) jika menjalankan `joy_node`.

Kontrol bawaan:
  - Stick Kiri Atas/Bawah (atau D-Pad Atas/Bawah) : Maju / Mundur (linear.x)
  - Stick Kiri/Kanan atau Stick Kanan Kiri/Kanan   : Belok Kiri / Kanan (angular.z)
  - R1 / RB (tahan)                                : Turbo kecepatan (1.5x)
  - B / Circle                                     : Stop darurat (0.0)
  - Parameter opsional `require_deadman:=true`     : Wajib tahan L1/LB untuk jalan (aman utk robot real)

Cara jalankan (Simulasi & Robot Fisik sama persis):
  ros2 run robot_patrol_nav joystick_teleop.py
"""

import array
import fcntl
import os
import select
import struct
import threading
import time

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Joy

# Konstanta ioctl & event Linux joystick (/usr/include/linux/joystick.h & input-event-codes.h)
JSIOCGAXES = 0x80016A11
JSIOCGBUTTONS = 0x80016A12
JSIOCGAXMAP = 0x80406A32
JSIOCGBTNMAP = 0x80406A34

ABS_X = 0x00
ABS_Y = 0x01
ABS_Z = 0x02
ABS_RX = 0x03
ABS_HAT0X = 0x10
ABS_HAT0Y = 0x11

BTN_EAST = 0x131   # B / Circle -> Stop
BTN_TL = 0x136     # L1 / LB    -> Deadman switch (opsional)
BTN_TR = 0x137     # R1 / RB    -> Turbo


def _ioctl_js_name(fd: int) -> str:
    buf = array.array('B', [0] * 128)
    fcntl.ioctl(fd, 0x80006A13 + (0x10000 * len(buf)), buf)
    return buf.tobytes().split(b'\x00', 1)[0].decode(errors='ignore')


class PhysicalJoystickTeleop(Node):
    """Node ROS 2 untuk menggerakkan robot lewat joystick fisik ke /cmd_vel."""

    def __init__(self):
        super().__init__('joystick_teleop')

        self.declare_parameter('cmd_topic', '/cmd_vel')
        self.declare_parameter('joy_topic', '/joy')
        self.declare_parameter('js_device', '/dev/input/js0')
        self.declare_parameter('max_linear', 0.8)
        self.declare_parameter('max_angular', 1.2)
        self.declare_parameter('turbo_scale', 1.5)
        self.declare_parameter('dpad_scale', 0.6)
        self.declare_parameter('deadzone', 0.08)
        self.declare_parameter('invert_linear', False)
        self.declare_parameter('invert_angular', False)
        self.declare_parameter('require_deadman', False)
        # Indeks fallback jika input berasal dari topik /joy eksternal
        self.declare_parameter('axis_linear', 1)
        self.declare_parameter('axis_angular', 0)
        self.declare_parameter('axis_angular_alt', 2)
        self.declare_parameter('enable_button', 4)
        self.declare_parameter('turbo_button', 5)
        self.declare_parameter('stop_button', 1)

        self._cmd_topic = str(self.get_parameter('cmd_topic').value)
        self._joy_topic = str(self.get_parameter('joy_topic').value)
        self._js_dev = str(self.get_parameter('js_device').value)
        self._max_linear = float(self.get_parameter('max_linear').value)
        self._max_angular = float(self.get_parameter('max_angular').value)
        self._turbo_scale = float(self.get_parameter('turbo_scale').value)
        self._dpad_scale = float(self.get_parameter('dpad_scale').value)
        self._deadzone = float(self.get_parameter('deadzone').value)
        self._inv_lin = bool(self.get_parameter('invert_linear').value)
        self._inv_ang = bool(self.get_parameter('invert_angular').value)
        self._require_deadman = bool(self.get_parameter('require_deadman').value)

        self._fb_ax_lin = int(self.get_parameter('axis_linear').value)
        self._fb_ax_ang = int(self.get_parameter('axis_angular').value)
        self._fb_ax_ang_alt = int(self.get_parameter('axis_angular_alt').value)
        self._fb_enable_btn = int(self.get_parameter('enable_button').value)
        self._fb_turbo_btn = int(self.get_parameter('turbo_button').value)
        self._fb_stop_btn = int(self.get_parameter('stop_button').value)

        # QoS RELIABLE agar cocok untuk ros_gz_bridge (simulasi) & stm32_base_node (robot fisik)
        qos_cmd = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self._pub = self.create_publisher(Twist, self._cmd_topic, qos_cmd)
        self._joy_sub = self.create_subscription(Joy, self._joy_topic, self._on_ros_joy, 10)

        self._lock = threading.Lock()
        self._hw_axes = (0.0, 0.0)
        self._hw_active = False
        self._ros_axes = (0.0, 0.0)
        self._ros_time = 0.0
        self._zero_burst_left = 0
        self._last_log_t = 0.0
        self._last_logged_cmd = (0.0, 0.0)
        self._stop_flag = False

        self._shutdown = threading.Event()
        self._thread = threading.Thread(target=self._linux_js_loop, daemon=True)
        self._thread.start()

        self._timer = self.create_timer(0.05, self._publish_loop)  # 20 Hz
        self.get_logger().info(
            f'Joystick fisik siap -> {self._cmd_topic} (device={self._js_dev}, '
            f'max_v={self._max_linear:.2f} m/s, max_w={self._max_angular:.2f} rad/s, '
            f'deadman={self._require_deadman})'
        )

    def _deadzone_val(self, val: float) -> float:
        if abs(val) < self._deadzone:
            return 0.0
        sign = 1.0 if val > 0.0 else -1.0
        scaled = (abs(val) - self._deadzone) / max(1e-6, 1.0 - self._deadzone)
        return max(-1.0, min(1.0, sign * scaled))

    def _decode_state(self, axes, buttons, mapping):
        def get_ax(idx):
            return float(axes[idx]) if (idx is not None and 0 <= idx < len(axes)) else 0.0

        def get_bt(idx):
            return bool(buttons[idx]) if (idx is not None and 0 <= idx < len(buttons)) else False

        if get_bt(mapping['stop']):
            return (0.0, 0.0, True)

        if self._require_deadman and not get_bt(mapping['deadman']):
            return (0.0, 0.0, False)

        raw_lin = get_ax(mapping['lin'])
        raw_ang = get_ax(mapping['ang'])
        if abs(raw_ang) < self._deadzone and mapping['ang_alt'] is not None:
            raw_ang = get_ax(mapping['ang_alt'])

        lin = self._deadzone_val(-raw_lin if self._inv_lin else raw_lin)
        ang = self._deadzone_val(-raw_ang if self._inv_ang else raw_ang)

        # D-Pad sebagai kontrol halus tambahan bila stick utama netral
        if lin == 0.0 and mapping['hat_y'] is not None:
            hat_y = get_ax(mapping['hat_y'])
            if abs(hat_y) > 0.5:
                lin = (1.0 if hat_y > 0 else -1.0) * self._dpad_scale * (-1.0 if self._inv_lin else 1.0)
        if ang == 0.0 and mapping['hat_x'] is not None:
            hat_x = get_ax(mapping['hat_x'])
            if abs(hat_x) > 0.5:
                ang = (1.0 if hat_x > 0 else -1.0) * self._dpad_scale * (-1.0 if self._inv_ang else 1.0)

        if get_bt(mapping['turbo']):
            lin *= self._turbo_scale
            ang *= self._turbo_scale

        return (lin, ang, False)

    def _on_ros_joy(self, msg: Joy):
        mapping = {
            'lin': self._fb_ax_lin,
            'ang': self._fb_ax_ang,
            'ang_alt': self._fb_ax_ang_alt,
            'hat_x': None,
            'hat_y': None,
            'deadman': self._fb_enable_btn,
            'turbo': self._fb_turbo_btn,
            'stop': self._fb_stop_btn,
        }
        lin, ang, stopped = self._decode_state(msg.axes, msg.buttons, mapping)
        with self._lock:
            self._ros_axes = (lin, ang)
            self._ros_time = time.monotonic()
            if stopped:
                self._stop_flag = True
                self._zero_burst_left = 6

    def _build_hw_mapping(self, fd: int):
        n_ax = struct.unpack('B', fcntl.ioctl(fd, JSIOCGAXES, b'\x00'))[0]
        n_bt = struct.unpack('B', fcntl.ioctl(fd, JSIOCGBUTTONS, b'\x00'))[0]

        ax_map = array.array('B', [0] * 64)
        fcntl.ioctl(fd, JSIOCGAXMAP, ax_map)
        ax_codes = list(ax_map[:n_ax])

        bt_map = array.array('H', [0] * 512)
        fcntl.ioctl(fd, JSIOCGBTNMAP, bt_map)
        bt_codes = list(bt_map[:n_bt])

        def find_ax(code, fallback=None):
            return ax_codes.index(code) if code in ax_codes else fallback

        def find_bt(code, fallback=None):
            return bt_codes.index(code) if code in bt_codes else fallback

        ang_alt = find_ax(ABS_RX, find_ax(ABS_Z, None))
        mapping = {
            'lin': find_ax(ABS_Y, self._fb_ax_lin),
            'ang': find_ax(ABS_X, self._fb_ax_ang),
            'ang_alt': ang_alt,
            'hat_x': find_ax(ABS_HAT0X, None),
            'hat_y': find_ax(ABS_HAT0Y, None),
            'deadman': find_bt(BTN_TL, self._fb_enable_btn),
            'turbo': find_bt(BTN_TR, self._fb_turbo_btn),
            'stop': find_bt(BTN_EAST, self._fb_stop_btn),
        }
        return _ioctl_js_name(fd), n_ax, n_bt, mapping

    def _linux_js_loop(self):
        fmt = 'IhBB'
        ev_size = struct.calcsize(fmt)
        warned_missing = False

        while not self._shutdown.is_set():
            if not os.path.exists(self._js_dev):
                with self._lock:
                    self._hw_active = False
                    self._hw_axes = (0.0, 0.0)
                if not warned_missing:
                    self.get_logger().warn(f'Menunggu joystick fisik di {self._js_dev} (atau topik {self._joy_topic})...')
                    warned_missing = True
                time.sleep(1.0)
                continue

            fd = None
            try:
                fd = os.open(self._js_dev, os.O_RDONLY | os.O_NONBLOCK)
                js_name, n_ax, n_bt, mapping = self._build_hw_mapping(fd)
                warned_missing = False
                axes = [0.0] * max(n_ax, 8)
                buttons = [0] * max(n_bt, 16)

                with self._lock:
                    self._hw_active = True
                self.get_logger().info(
                    f"Joystick terhubung: '{js_name}' ({self._js_dev}, {n_ax} axes, {n_bt} buttons) | "
                    f"ax(lin={mapping['lin']}, ang={mapping['ang']}, alt={mapping['ang_alt']}), "
                    f"btn(stop={mapping['stop']}, turbo={mapping['turbo']}, deadman={mapping['deadman']})"
                )

                while not self._shutdown.is_set():
                    rlist, _, _ = select.select([fd], [], [], 0.2)
                    if not rlist:
                        continue
                    while not self._shutdown.is_set():
                        try:
                            ev = os.read(fd, ev_size)
                        except BlockingIOError:
                            break
                        if not ev or len(ev) < ev_size:
                            raise OSError('Joystick disconnected')
                        _, val, ev_type, num = struct.unpack(fmt, ev)
                        base_type = ev_type & ~0x80
                        if base_type == 0x01 and num < len(buttons):
                            buttons[num] = int(val)
                        elif base_type == 0x02 and num < len(axes):
                            # Konvensi Linux jsdev: atas/kiri negatif -> balik menjadi +linear.x / +angular.z
                            axes[num] = max(-1.0, min(1.0, -val / 32767.0))

                    lin, ang, stopped = self._decode_state(axes, buttons, mapping)
                    with self._lock:
                        self._hw_axes = (lin, ang)
                        if stopped:
                            self._stop_flag = True
                            self._zero_burst_left = 6
            except OSError:
                with self._lock:
                    self._hw_active = False
                    self._hw_axes = (0.0, 0.0)
                    self._zero_burst_left = 6
                self.get_logger().warn(f'Joystick {self._js_dev} terputus — mengirim stop & menunggu sambung ulang...')
                time.sleep(1.0)
            finally:
                if fd is not None:
                    try:
                        os.close(fd)
                    except OSError:
                        pass

    def _publish_loop(self):
        now = time.monotonic()
        with self._lock:
            lin_norm, ang_norm = 0.0, 0.0
            if self._stop_flag:
                self._stop_flag = False
            elif self._hw_active and (abs(self._hw_axes[0]) > 1e-3 or abs(self._hw_axes[1]) > 1e-3):
                lin_norm, ang_norm = self._hw_axes
            elif (now - self._ros_time) < 0.5 and (abs(self._ros_axes[0]) > 1e-3 or abs(self._ros_axes[1]) > 1e-3):
                lin_norm, ang_norm = self._ros_axes

            vx = lin_norm * self._max_linear
            wz = ang_norm * self._max_angular
            moving = abs(vx) > 1e-4 or abs(wz) > 1e-4

            if moving:
                self._zero_burst_left = 6
                should_pub = True
            elif self._zero_burst_left > 0:
                self._zero_burst_left -= 1
                should_pub = True
            else:
                should_pub = False

        if should_pub:
            msg = Twist()
            msg.linear.x = float(vx)
            msg.angular.z = float(wz)
            self._pub.publish(msg)

            if (abs(vx - self._last_logged_cmd[0]) > 0.05 or abs(wz - self._last_logged_cmd[1]) > 0.08 or (now - self._last_log_t) > 1.0):
                self._last_log_t = now
                self._last_logged_cmd = (vx, wz)
                self.get_logger().info(f'cmd_vel -> linear.x={vx:+.2f} m/s, angular.z={wz:+.2f} rad/s')

    def stop_and_cleanup(self):
        self._shutdown.set()
        zero = Twist()
        for _ in range(5):
            try:
                self._pub.publish(zero)
            except Exception:
                break


def main():
    rclpy.init()
    node = PhysicalJoystickTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_and_cleanup()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
