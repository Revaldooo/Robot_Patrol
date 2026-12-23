#!/usr/bin/env python3
"""Driver stereo UVC ringan (tanpa ZED SDK / CUDA) untuk kamera ZED 2i di laptop/CPU.

Menangkap stream UVC side-by-side ZED 2i (VGA/HD720/HD1080), mengambil kalibrasi
pabrik resmi Stereolabs (SNxxxx.conf), melakukan stereo rectification di CPU OpenCV,
dan mem-publish pasangan topik stereo ter-sinkronisasi untuk `stereo_odometry` & `rtabmap`:
  - /zed/zed_node/left/image_rect_color
  - /zed/zed_node/left/camera_info
  - /zed/zed_node/right/image_rect_color
  - /zed/zed_node/right/camera_info
"""

import configparser
import glob
import math
import os
import urllib.request

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image


RES_PROFILES = {
    'VGA': (672, 376, 'VGA'),
    'HD720': (1280, 720, 'HD'),
    'HD1080': (1920, 1080, 'FHD'),
}


def find_zed_serial() -> str:
    """Cari serial number kamera Stereolabs (idVendor=2b03) di sysfs USB Linux."""
    for vpath in sorted(glob.glob('/sys/bus/usb/devices/*/idVendor')):
        try:
            with open(vpath, 'r', encoding='utf-8') as f:
                vid = f.read().strip().lower()
            if vid != '2b03':
                continue
            ser_path = os.path.join(os.path.dirname(vpath), 'serial')
            if os.path.exists(ser_path):
                with open(ser_path, 'r', encoding='utf-8') as sf:
                    sn = sf.read().strip()
                if sn.isdigit():
                    return sn
        except OSError:
            continue
    return ''


def find_zed_video_devices() -> list:
    """Cari path /dev/video* milik kamera ZED / Stereolabs."""
    candidates = []
    for name_path in sorted(glob.glob('/sys/class/video4linux/video*/name')):
        dev_name = os.path.basename(os.path.dirname(name_path))
        dev_path = f'/dev/{dev_name}'
        try:
            with open(name_path, 'r', encoding='utf-8') as f:
                label = f.read().strip().lower()
            vid_path = os.path.realpath(os.path.join(os.path.dirname(name_path), 'device', '..', 'idVendor'))
            vid = ''
            if os.path.exists(vid_path):
                with open(vid_path, 'r', encoding='utf-8') as vf:
                    vid = vf.read().strip().lower()
            if 'zed' in label or vid == '2b03':
                candidates.append(dev_path)
        except OSError:
            continue
    return candidates


def download_or_load_calib(serial: str, explicit_path: str, logger) -> str:
    if explicit_path:
        if os.path.exists(explicit_path):
            return explicit_path
        logger.warn(f'File kalibrasi {explicit_path} tidak ditemukan!')

    if not serial:
        return ''

    calib_dir = os.path.expanduser('~/.ros/zed_calib')
    os.makedirs(calib_dir, exist_ok=True)
    local_conf = os.path.join(calib_dir, f'SN{serial}.conf')
    if os.path.exists(local_conf) and os.path.getsize(local_conf) > 100:
        logger.info(f'Memakai cache kalibrasi ZED: {local_conf}')
        return local_conf

    url = f'https://calib.stereolabs.com/?SN={serial}'
    try:
        logger.info(f'Mengunduh kalibrasi pabrik ZED SN{serial} dari {url}...')
        req = urllib.request.Request(url, headers={'User-Agent': 'robot_patrol_zed_oc/1.0'})
        with urllib.request.urlopen(req, timeout=8.0) as resp:
            content = resp.read().decode('utf-8', errors='ignore')
        if '[LEFT_CAM_' in content and '[STEREO]' in content:
            with open(local_conf, 'w', encoding='utf-8') as f:
                f.write(content)
            logger.info(f'Kalibrasi ZED tersimpan di {local_conf}')
            return local_conf
    except Exception as exc:
        logger.warn(f'Gagal mengunduh kalibrasi SN{serial} ({exc}).')
    return ''


def load_stereo_calibration(conf_path: str, eye_w: int, eye_h: int, tag: str, logger):
    """Parse SNxxxx.conf Stereolabs dan hitung peta rektifikasi OpenCV."""
    cp = configparser.ConfigParser()
    if conf_path and cp.read(conf_path):
        l_sec = f'LEFT_CAM_{tag}'
        r_sec = f'RIGHT_CAM_{tag}'
        if cp.has_section(l_sec) and cp.has_section(r_sec) and cp.has_section('STEREO'):
            def read_cam(sec):
                fx = cp.getfloat(sec, 'fx')
                fy = cp.getfloat(sec, 'fy')
                cx = cp.getfloat(sec, 'cx')
                cy = cp.getfloat(sec, 'cy')
                k1 = cp.getfloat(sec, 'k1', fallback=0.0)
                k2 = cp.getfloat(sec, 'k2', fallback=0.0)
                p1 = cp.getfloat(sec, 'p1', fallback=0.0)
                p2 = cp.getfloat(sec, 'p2', fallback=0.0)
                k3 = cp.getfloat(sec, 'k3', fallback=0.0)
                K = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float64)
                D = np.array([k1, k2, p1, p2, k3], dtype=np.float64)
                return K, D

            K_l, D_l = read_cam(l_sec)
            K_r, D_r = read_cam(r_sec)
            baseline_m = abs(cp.getfloat('STEREO', 'Baseline')) / 1000.0
            rx = cp.getfloat('STEREO', f'RX_{tag}', fallback=0.0)
            cv_y = cp.getfloat('STEREO', f'CV_{tag}', fallback=0.0)
            rz = cp.getfloat('STEREO', f'RZ_{tag}', fallback=0.0)
            R, _ = cv2.Rodrigues(np.array([[rx], [cv_y], [rz]], dtype=np.float64))
            T = np.array([[-baseline_m], [0.0], [0.0]], dtype=np.float64)

            R1, R2, P1, P2, _, _, _ = cv2.stereoRectify(
                K_l, D_l, K_r, D_r, (eye_w, eye_h), R, T,
                flags=cv2.CALIB_ZERO_DISPARITY, alpha=0.0,
            )
            map_l = cv2.initUndistortRectifyMap(K_l, D_l, R1, P1, (eye_w, eye_h), cv2.CV_16SC2)
            map_r = cv2.initUndistortRectifyMap(K_r, D_r, R2, P2, (eye_w, eye_h), cv2.CV_16SC2)
            logger.info(f'Kalibrasi stereo {tag} aktif (baseline={baseline_m * 1000:.2f} mm, fx={P1[0,0]:.1f}).')
            return map_l, map_r, P1, P2

    # Fallback nominal ZED 2i (FOV ~110 deg, baseline 120 mm) jika belum ada .conf
    logger.warn(
        'Memakai kalibrasi nominal ZED 2i (baseline 120 mm) karena file SNxxxx.conf belum tersedia. '
        'Hubungkan internet saat mencolokkan ZED 2i atau isi parameter calib_file.'
    )
    fx = (eye_w * 0.5) / math.tan(math.radians(102.0) * 0.5)
    fy = fx
    cx = eye_w * 0.5
    cy = eye_h * 0.5
    K = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float64)
    D = np.zeros(5, dtype=np.float64)
    R = np.eye(3, dtype=np.float64)
    T = np.array([[-0.120], [0.0], [0.0]], dtype=np.float64)
    R1, R2, P1, P2, _, _, _ = cv2.stereoRectify(K, D, K, D, (eye_w, eye_h), R, T, alpha=0.0)
    return None, None, P1, P2


def build_camera_info(width: int, height: int, frame_id: str, P: np.ndarray) -> CameraInfo:
    info = CameraInfo()
    info.header.frame_id = frame_id
    info.width = width
    info.height = height
    info.distortion_model = 'plumb_bob'
    info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
    info.k = [
        float(P[0, 0]), 0.0, float(P[0, 2]),
        0.0, float(P[1, 1]), float(P[1, 2]),
        0.0, 0.0, 1.0,
    ]
    info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    info.p = [float(v) for v in P.reshape(-1)]
    return info


class ZedOpenCaptureStereoNode(Node):
    """Node ROS 2 untuk membaca ZED 2i via UVC/OpenCV tanpa ZED SDK."""

    def __init__(self):
        super().__init__('zed_open_capture_stereo')

        self.declare_parameter('camera_name', 'zed')
        self.declare_parameter('resolution', 'VGA')
        self.declare_parameter('fps', 15.0)
        self.declare_parameter('video_device', 'auto')
        self.declare_parameter('serial', '')
        self.declare_parameter('calib_file', '')
        self.declare_parameter('frame_id', 'zed_left_camera_optical_frame')
        self.declare_parameter('synthetic_test', False)

        cam_name = str(self.get_parameter('camera_name').value)
        res_name = str(self.get_parameter('resolution').value).upper()
        if res_name not in RES_PROFILES:
            self.get_logger().warn(f'Resolusi {res_name} tidak dikenal, memakai VGA.')
            res_name = 'VGA'
        self._eye_w, self._eye_h, tag = RES_PROFILES[res_name]
        self._fps = float(self.get_parameter('fps').value)
        self._frame_id = str(self.get_parameter('frame_id').value)
        self._synthetic = bool(self.get_parameter('synthetic_test').value)

        serial = str(self.get_parameter('serial').value).strip() or find_zed_serial()
        explicit_calib = str(self.get_parameter('calib_file').value).strip()
        conf_path = download_or_load_calib(serial, explicit_calib, self.get_logger())
        self._map_l, self._map_r, P1, P2 = load_stereo_calibration(
            conf_path, self._eye_w, self._eye_h, tag, self.get_logger()
        )
        self._info_l_tpl = build_camera_info(self._eye_w, self._eye_h, self._frame_id, P1)
        self._info_r_tpl = build_camera_info(self._eye_w, self._eye_h, self._frame_id, P2)

        ns = f'/{cam_name}/zed_node'
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        self._pub_l_img = self.create_publisher(Image, f'{ns}/left/image_rect_color', qos)
        self._pub_l_info = self.create_publisher(CameraInfo, f'{ns}/left/camera_info', qos)
        self._pub_r_img = self.create_publisher(Image, f'{ns}/right/image_rect_color', qos)
        self._pub_r_info = self.create_publisher(CameraInfo, f'{ns}/right/camera_info', qos)

        self._cap = None
        self._synth_phase = 0
        if not self._synthetic:
            self._open_camera(str(self.get_parameter('video_device').value).strip())

        self._timer = self.create_timer(1.0 / max(1.0, self._fps), self._grab_and_publish)
        self.get_logger().info(
            f'ZED Stereo CPU aktif -> {ns}/left|right/image_rect_color ({self._eye_w}x{self._eye_h} @ {self._fps:.0f} Hz, '
            f'SN={serial or "-"}, synthetic={self._synthetic})'
        )

    def _open_camera(self, requested_dev: str):
        devs = find_zed_video_devices() if requested_dev in ('', 'auto') else [requested_dev]
        if not devs:
            self.get_logger().error(
                'Kamera ZED 2i tidak terdeteksi di USB (/dev/video*)! Colokkan ke port USB 3.0 lalu jalankan ulang.'
            )
            return

        target_w, target_h = self._eye_w * 2, self._eye_h
        for dev in devs:
            cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
            if not cap.isOpened():
                continue
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'YUYV'))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, target_w)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, target_h)
            cap.set(cv2.CAP_PROP_FPS, self._fps)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            ok, frame = cap.read()
            if ok and frame is not None and frame.shape[1] >= target_w:
                self._cap = cap
                self.get_logger().info(f'Kamera ZED terbuka di {dev} ({frame.shape[1]}x{frame.shape[0]}).')
                return
            cap.release()

        self.get_logger().error(f'Gagal membuka stream stereo ZED di perangkat: {devs}')

    def _make_image_msg(self, bgr: np.ndarray, stamp) -> Image:
        msg = Image()
        msg.header.stamp = stamp
        msg.header.frame_id = self._frame_id
        msg.height = bgr.shape[0]
        msg.width = bgr.shape[1]
        msg.encoding = 'bgr8'
        msg.is_bigendian = False
        msg.step = int(bgr.shape[1] * 3)
        msg.data = bgr.tobytes()
        return msg

    def _grab_synthetic_pair(self):
        # Pasangan stereo sintetis bertekstur unik (tanpa pola berulang) untuk uji pipeline
        w, h = self._eye_w, self._eye_h
        rng = np.random.default_rng(42)
        canvas = np.full((h, w + 80, 3), 230, dtype=np.uint8)
        for _ in range(180):
            cx = int(rng.integers(30, w + 60))
            cy = int(rng.integers(20, h - 20))
            r = int(rng.integers(5, 18))
            col = tuple(int(c) for c in rng.integers(20, 200, size=3))
            cv2.circle(canvas, (cx, cy), r, col, -1)
        shift_x = min(20, self._synth_phase)
        self._synth_phase += 1
        left = canvas[:, 8 + shift_x:8 + shift_x + w].copy()
        right = canvas[:, 24 + shift_x:24 + shift_x + w].copy()  # Disparity +16 px (di depan kamera)
        return left, right

    def _grab_and_publish(self):
        if self._synthetic:
            left_raw, right_raw = self._grab_synthetic_pair()
        else:
            if self._cap is None:
                return
            ok, frame = self._cap.read()
            if not ok or frame is None:
                self.get_logger().warn('Frame ZED gagal dibaca dari USB.', throttle_duration_sec=2.0)
                return
            mid = frame.shape[1] // 2
            left_raw = frame[:, :mid]
            right_raw = frame[:, mid:]

        if self._map_l is not None and self._map_r is not None:
            left_rect = cv2.remap(left_raw, self._map_l[0], self._map_l[1], cv2.INTER_LINEAR)
            right_rect = cv2.remap(right_raw, self._map_r[0], self._map_r[1], cv2.INTER_LINEAR)
        else:
            left_rect = np.ascontiguousarray(left_raw)
            right_rect = np.ascontiguousarray(right_raw)

        stamp = self.get_clock().now().to_msg()
        self._info_l_tpl.header.stamp = stamp
        self._info_r_tpl.header.stamp = stamp

        self._pub_l_img.publish(self._make_image_msg(left_rect, stamp))
        self._pub_l_info.publish(self._info_l_tpl)
        self._pub_r_img.publish(self._make_image_msg(right_rect, stamp))
        self._pub_r_info.publish(self._info_r_tpl)

    def destroy_node(self):
        if self._cap is not None:
            self._cap.release()
            self._cap = None
        super().destroy_node()


def main():
    rclpy.init()
    node = ZedOpenCaptureStereoNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
