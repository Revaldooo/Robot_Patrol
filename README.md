# Robot Patrol Mobile (4WD PG45 + ZED 2i + Jetson Orin Nano)

Workspace ROS 2 (**Jazzy Jalisco**) untuk **simulasi Gazebo Harmonic** maupun **robot fisik** patroli 4 roda (motor PG45) menggunakan kamera stereo **Stereolabs ZED 2i** tanpa LiDAR.

## Struktur Paket

- `robot_patrol_description`: Model URDF/Xacro robot 4WD PG45 (`45 × 35 × 15 cm`, roda `Ø 14 cm`, ZED 2i di depan atas). Dipakai bersama di simulasi (`use_sim:=true`) dan robot real (`use_sim:=false`).
- `robot_patrol_sim`: Dunia simulasi **outdoor jalan aspal + trotoar** (`worlds/outdoor_street.sdf`) dan `ros_gz_bridge` yang memetakan topik Gazebo ke topik standar ZED 2i & PG45.
- `robot_patrol_nav`: Stack **EKF (`robot_localization`)** + **RTAB-Map** untuk *mapping* dan *lokalisasi* yang bisa jalan di simulasi (`use_sim_time:=true`) maupun robot real (`use_sim_time:=false`).

## Arsitektur Sensor & TF Tree

```text
map  ──(RTAB-Map)──▶  odom  ──(EKF: robot_localization)──▶  base_link  ──(URDF / robot_state_publisher)──▶  zed_camera_link
```

---

## Prasyarat Software (Ubuntu 24.04 + ROS 2 Jazzy)

### Untuk Simulasi di PC/Laptop:
```bash
sudo apt update
sudo apt install \
  ros-jazzy-ros-gz \
  ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-rtabmap-ros \
  ros-jazzy-robot-localization \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-nav2-route \
  ros-jazzy-teleop-twist-keyboard
```

### Tambahan untuk Robot Real (Jetson Orin Nano):
> **Catatan Jetson Orin Nano:** JetPack 6.x secara default berbasis Ubuntu 22.04. Untuk menjalankan **ROS 2 Jazzy** di Jetson Orin Nano, gunakan **Docker container** berbasis Ubuntu 24.04 (dengan dukungan GPU/ZED SDK) serta install `zed-ros2-wrapper`.

---

## Cara Build Workspace

```bash
cd ~/Documents/robot_patrol
colcon build --symlink-install
source install/setup.bash
```

---

## Menjalankan Mode Simulasi (Outdoor Jalan & Trotoar)

Setiap terminal baru yang dibuka di dalam workspace `~/Documents/robot_patrol` harus menjalankan `source install/setup.bash` terlebih dahulu.

### Skenario mapping klo pakai auto map
```bash
- ros2 launch robot_patrol_sim sim.launch.py
- ros2 launch robot_patrol_nav mapping.launch.py use_sim_time:=true use_ground_truth_odom:=true use_viz:=false
- ros2 launch robot_patrol_nav rviz.launch.py
- ros2 run robot_patrol_nav auto_map_route.py --ros-args -p use_sim_time:=true
```



### Skenario A: Mapping Area Baru (3 Terminal)

* **Terminal 1 — Gazebo Simulasi:**
  ```bash
  cd ~/Documents/robot_patrol && source install/setup.bash
  ros2 launch robot_patrol_sim sim.launch.py
  ```
* **Terminal 2 — RTAB-Map Mapping:**
  *(Gunakan `use_viz:=false` agar ringan saat keliling kampus; jika ingin memantau peta `/map`, buka RViz2 di terminal lain dengan `ros2 launch robot_patrol_nav rviz.launch.py use_sim_time:=true`)*
  ```bash
  cd ~/Documents/robot_patrol && source install/setup.bash
  ros2 launch robot_patrol_nav mapping.launch.py use_sim_time:=true use_viz:=false
  ```
* **Terminal 3 — Gerakkan Robot (Teleop):**
  ```bash
  ros2 run teleop_twist_keyboard teleop_twist_keyboard
  ```
  Jalankan robot perlahan menyusuri jalanan dekat trotoar. Setelah selesai:
  1. *(Opsional)* Jika ingin mengambil data **peta 2D (`.pgm` & `.yaml`)**, jalankan perintah ini di terminal baru **sebelum** menghentikan mapping di Terminal 2:
     ```bash
     mkdir -p ~/Documents/robot_patrol/maps
     ros2 run nav2_map_server map_saver_cli -f ~/Documents/robot_patrol/maps/campus_2d --ros-args -p use_sim_time:=true
     ```
  2. Tekan `Ctrl+C` pada **Terminal 2** dan tunggu hingga database selesai disimpan ke `~/.ros/rtabmap.db`, lalu salin ke folder `maps/`:
     ```bash
     mkdir -p ~/Documents/robot_patrol/maps
     cp ~/.ros/rtabmap.db ~/Documents/robot_patrol/maps/street_patrol.db
     ```

---

### Skenario B: Lokalisasi + Nav2 + Patroli Otomatis (4 Terminal)

* **Terminal 1 — Gazebo Simulasi:**
  ```bash
  cd ~/Documents/robot_patrol && source install/setup.bash
  ros2 launch robot_patrol_sim sim.launch.py
  ```
* **Terminal 2 — Lokalisasi (RTAB-Map) + Nav2 + Route Server:**
  ```bash
  cd ~/Documents/robot_patrol && source install/setup.bash
  ros2 launch robot_patrol_nav navigation.launch.py \
    use_sim_time:=true \
    database_path:=~/Documents/robot_patrol/maps/street_patrol.db
  ```
  *(Secara default `use_route_server:=true` aktif memakai `src/robot_patrol_nav/config/campus_route.geojson` agar path menempel trotoar & menyeberang tegak lurus. Untuk mematikan sementara: tambahkan `use_route_server:=false`.)*
* **Terminal 3 — RViz2 (Visualisasi Peta, Route Graph, & Nav2 Goal):**
  ```bash
  cd ~/Documents/robot_patrol && source install/setup.bash
  ros2 launch robot_patrol_nav rviz.launch.py use_sim_time:=true
  ```
* **Terminal 4 — Patroli 3 Pos (Pilih GUI atau Headless CLI):**
  *(Jalankan setelah Nav2 di Terminal 2 berstatus active; koordinat Pos tersimpan di `src/robot_patrol_nav/config/patrol_poses.yaml`)*
  ```bash
  cd ~/Documents/robot_patrol && source install/setup.bash
  # Mode GUI sederhana (tombol Pos 1, Pos 2, Pos 3, Home, START PATROL, & STOP):
  ros2 run robot_patrol_nav patrol_gui.py --ros-args -p use_sim_time:=true

  # Atau mode terminal tanpa GUI (otomatis looping 3 Pos):
  ros2 run robot_patrol_nav patrol_waypoints.py --ros-args -p use_sim_time:=true
  ```

### Edit Graf Rute Trotoar (`campus_route.geojson`)
Jika ingin menggeser/menambah jalur pinggir trotoar dan titik penyeberangan secara visual di atas peta 2D hasil mapping (`campus_2d.yaml`):
```bash
ros2 launch nav2_rviz_plugins route_tool.launch.py \
  yaml_filename:=$HOME/Documents/robot_patrol/maps/campus_2d.yaml
```
Atau generate ulang otomatis dari `map.osm` sesuai koordinat spawn mapping:
```bash
ros2 run robot_patrol_nav generate_campus_route.py --origin-x 34.5 --origin-y 74.8 --origin-yaw -1.72
```

---

## Uji Mapping Langsung dengan ZED 2i (Handheld / Tanpa STM32)

Untuk mencoba *mapping* langsung memakai kamera **ZED 2i** via USB (dipegang tangan sambil berjalan kaki, tanpa perlu menjalankan robot/STM32 dulu):

### 1. Prasyarat Driver ZED 2i (di PC NVIDIA GPU atau Jetson Orin Nano)
1. Install **Stereolabs ZED SDK** sesuai OS & CUDA (hasil instalasi berada di `/usr/local/zed`).
2. Clone & build `zed-ros2-wrapper` di workspace ROS 2 Jazzy (di luar atau di dalam `src/`):
   ```bash
   cd ~/Documents/robot_patrol/src
   git clone --recursive https://github.com/stereolabs/zed-ros2-wrapper.git
   cd ~/Documents/robot_patrol
   rosdep install --from-paths src/zed-ros2-wrapper --ignore-src -r -y
   colcon build --symlink-install --cmake-args=-DCMAKE_BUILD_TYPE=Release
   source install/setup.bash
   ```

### 2. Jalankan Mapping Handheld (1–2 Terminal)
* **Terminal 1 — Jalankan Kamera ZED 2i + RTAB-Map (mode pegang tangan 6DoF):**
  ```bash
  cd ~/Documents/robot_patrol && source install/setup.bash
  ros2 launch robot_patrol_nav zed_direct_mapping.launch.py handheld:=true use_viz:=true
  ```
  *(Jika `rtabmap_viz` berat, ubah `use_viz:=false` dan buka RViz2 di Terminal 2. Jika memakai `zed-ros2-wrapper` v4 lama, tambahkan `zed_wrapper_v5:=false`.)*

  Terminal 2 - jalankan ini di dalam zed_ws
  ```bash
  source ~/zed_ws/install/setup.bash ros2 launch zed_wrapper zed_camera.launch.py camera_model:=zed2i
  ```

* **Terminal 3 *(Opsional)* — Pantau di RViz2:**
  ```bash
  cd ~/Documents/robot_patrol && source install/setup.bash
  ros2 launch robot_patrol_nav rviz.launch.py use_sim_time:=false
  ```
* **Simpan Hasil Mapping:**
  1. *(Opsional, sebelum `Ctrl+C` Terminal 1)* Simpan peta 2D `.pgm` & `.yaml`:
     ```bash
     ros2 run nav2_map_server map_saver_cli -f ~/Documents/robot_patrol/maps/zed_direct_2d
     ```
  2. Tekan **`Ctrl+C`** di Terminal 1 — database tersimpan otomatis di `~/.ros/rtabmap_zed_direct.db`.

---

### 3. Uji ZED 2i di Laptop Tanpa GPU NVIDIA (CPU Stereo OpenCV + RTAB-Map Stereo)
Jika laptop/PC tidak memiliki GPU NVIDIA CUDA (mis. AMD Radeon), jalankan node stereo UVC CPU (`zed_open_capture_stereo.py`) bersama `stereo_odometry` + `rtabmap` mode stereo:

* **Mode Handheld (dipegang tangan, tanpa robot):**
  ```bash
  cd ~/Documents/robot_patrol && source install/setup.bash
  ros2 launch robot_patrol_nav zed_stereo_cpu_mapping.launch.py resolution:=VGA handheld:=true use_viz:=true use_rviz:=true
  ```
* **Mode Robot Real dari Laptop Non-NVIDIA (`robot_mode:=true`, EKF 4 encoder + BNO08x + Stereo CPU):**
  ```bash
  # Terminal 1 — Driver STM32 & URDF:
  ros2 launch robot_patrol_base base.launch.py

  # Terminal 2 — Mapping Stereo CPU + EKF (ekf_real.yaml) + RViz2 (/map 2D):
  ros2 launch robot_patrol_nav zed_stereo_cpu_mapping.launch.py robot_mode:=true use_viz:=false use_rviz:=true

  # Terminal 3 — Joystick:
  ros2 run robot_patrol_nav joystick_teleop.py --ros-args -p max_angular:=3.0
  ```
* **Mode Navigasi 2D dengan Peta `.yaml` (`navigation_2d.launch.py` -> `maps/campus_asli.yaml`):**
  ```bash
  # Terminal 1 — Driver STM32 & URDF:
  ros2 launch robot_patrol_base base.launch.py

  # Terminal 2 — Nav2 + map_server (campus_asli.yaml) + EKF + Stereo CPU PointCloud + RViz2:
  ros2 launch robot_patrol_nav navigation_2d.launch.py map:=$HOME/Documents/robot_patrol/maps/campus_asli.yaml

  # Terminal 3 (opsional) — Joystick atau Patrol GUI:
  ros2 run robot_patrol_nav joystick_teleop.py --ros-args -p max_angular:=3.0
  ```
  *(Secara default `cpu_stereo:=true` untuk laptop tanpa GPU NVIDIA dan `use_rtabmap_loc:=true` memakai `~/.ros/rtabmap_zed_stereo.db` untuk koreksi `map -> odom`; tambahkan `use_rtabmap_loc:=false` jika ingin memakai odometry saja tanpa relokalisasi `.db`, atau `cpu_stereo:=false` saat dijalankan di Jetson dengan `zed_wrapper`.)*

*(Colokkan ZED 2i ke port USB 3.0; file kalibrasi pabrik `SNxxxx.conf` akan diunduh otomatis ke `~/.ros/zed_calib/` jika terhubung internet. Sebelum `Ctrl+C` simpan 2D `.pgm/.yaml` dengan `ros2 run nav2_map_server map_saver_cli -f ~/Documents/robot_patrol/maps/campus_cpu_2d`, lalu `Ctrl+C` untuk menyimpan `~/.ros/rtabmap_zed_stereo.db`.)*

---

## Pindah ke Robot Real (Jetson / Laptop + STM32 W5500 Ethernet)

Package `robot_patrol_base` berkomunikasi lewat **UDP Ethernet** (`CmdPacket` 9 byte @ 50 Hz ke `192.168.0.50:5000`, `TelemPacket` 77 byte @ 20 Hz ke port lokal `5001`) sesuai firmware `firmware/stm32/`.

> **Konfigurasi IP Ethernet PC/Jetson:** Pastikan interface LAN yang terhubung ke modul W5500 STM32 memiliki IP statik **`192.168.0.28/24`** (karena `PC_IP` di `firmware/stm32/Core/Inc/config.h` ditujukan ke `192.168.0.28:5001`).

1. **Terminal 1 — Jalankan Driver STM32 Ethernet & URDF Robot Real:**
   ```bash
   cd ~/Documents/robot_patrol && source install/setup.bash
   ros2 launch robot_patrol_base base.launch.py
   ```
   *(Node ini mem-publish `/wheel_odom`, `/stm32/imu/data` dari BNO08x, `/stm32/yaw`, `/stm32/current_ch1`, `/stm32/current_ch2`, `/stm32/flags`, `/stm32/estop`, dan `/stm32/gps/fix`, serta mendengarkan `/cmd_vel`.)*
2. **Terminal 2 — Jalankan Stack Navigasi/Mapping (`use_sim_time:=false`):**
   ```bash
   cd ~/Documents/robot_patrol && source install/setup.bash
   # Mapping area nyata:
   ros2 launch robot_patrol_nav mapping.launch.py use_sim_time:=false
   # atau Navigasi + Route Server:
   ros2 launch robot_patrol_nav navigation.launch.py use_sim_time:=false database_path:=~/Documents/robot_patrol/maps/street_patrol.db
   ```
   *(Secara default saat `use_sim_time:=false`, EKF memakai `config/ekf_real.yaml` yang menggabungkan `/wheel_odom` + `/zed/zed_node/odom` + `/stm32/imu/data` Razor IMU.)*

### Mode 1 Launch Lengkap di PC/Jetson GPU NVIDIA (`gpu_robot.launch.py`)
Jika sudah berjalan di komputer/Jetson dengan **GPU NVIDIA + ZED SDK (`zed_wrapper`)**, seluruh driver STM32, ZED 2i GPU, EKF, dan RTAB-Map/Nav2 bisa dijalankan dari **1 perintah**:
```bash
# Mapping + Joystick + RViz2 dalam 1 launch:
ros2 launch robot_patrol_nav gpu_robot.launch.py mode:=mapping use_joystick:=true use_rviz:=true

# Atau Navigasi Nav2 memakai peta 2D .yaml:
ros2 launch robot_patrol_nav gpu_robot.launch.py mode:=nav2_2d map:=$HOME/Documents/robot_patrol/maps/campus_asli.yaml use_rviz:=true
```
