# ROBOTIS OP3 ROS2 Workspace

ROS 2 Jazzy workspace untuk robot humanoid ROBOTIS OP3. Workspace ini mencakup kontrol robot, sensor fusion, walking pattern, dan tools pengembangan.

> **Modifikasi**: IMU yaw menggunakan raw sensor fusion dari OpenCR (bukan integrasi gyro). Lihat bagian [IMU Yaw Mode](#imu-yaw-mode) untuk detail.

---

## Table of Contents

- [Prerequisites](#prerequisites)
- [Build](#build)
- [IMU Yaw Mode](#imu-yaw-mode)
- [Voltage Monitoring](#voltage-monitoring)
- [Running the Robot](#running-the-robot)
- [Workspace Packages](#workspace-packages)
- [Hardware Specifications](#hardware-specifications)
- [Troubleshooting](#troubleshooting)
- [Documentation](#documentation)

---

## Prerequisites

- **OS**: Ubuntu 22.04/24.04 atau WSL2
- **ROS**: ROS 2 Jazzy
- **RAM**: Minimum 8GB, rekomendasi 16GB
- **Build System**: colcon + ament_cmake

---

## Build

### Build Seluruh Workspace

```bash
cd ~/robotis_ws
colcon build
source install/setup.bash
```

### Build Per-Package

```bash
colcon build --packages-select open_cr_module
colcon build --packages-select op3_walking_module
```

### Build dengan Parallel Workers

Ada **dua level paralelisme** saat `colcon build`, keduanya default = jumlah CPU core:

1. **Paket paralel** (`--parallel-workers`): berapa paket dibangun bersamaan.
2. **Compiler paralel per paket** (`make -j`): colcon-cmake menjalankan `make -j<jumlah-core>` di dalam tiap paket — ini yang paling boros RAM kalau tidak dibatasi.

`colcon_defaults.yaml` di root workspace sudah diset `parallel-workers: 2` (otomatis dibaca colcon, berlaku untuk semua perintah `colcon build`).

**`MAKEFLAGS="-j2 -l4"` sudah di-set otomatis di `~/.bashrc`** — semua `colcon build` dari terminal langsung aman tanpa prefix. Override hanya bila perlu:

```bash
# Sistem dengan RAM terbatas (7-8 GB): batasi KEDUA level (default di mesin ini)
MAKEFLAGS="-j2 -l4" colcon build

# Sistem dengan RAM cukup (16 GB+)
MAKEFLAGS="-j4 -l8" colcon build --parallel-workers 4
```

> `MAKEFLAGS="-jN"` membuat colcon memakai `-jN` alih-alih `-j<jumlah-core>` bawaan, sehingga total `g++` proses tetap terkendali. CLI tool (`robotis_cli.py`) juga sudah menerapkan ini otomatis.

> **Peringatan (riwayat crash)**: build manual tanpa `MAKEFLAGS` di mesin 8 GB pernah menyebabkan freeze total dan reboot 2× saat meng-compile paket Qt (`op3_gui_demo`, `op3_offset_tuner_client`) dengan `make -j16` × 2 paket paralel. Pastikan `echo $MAKEFLAGS` mengembalikan `-j2 -l4` sebelum build besar.

Cek pemakaian RAM saat build:

```bash
free -h        # di terminal lain
```

### Clean Build

```bash
rm -rf build/ install/ log/
colcon build
```

### CLI Tool

```bash
python3 -m venv venv
source venv/bin/activate
pip install inquirer
python3 robotis_cli.py
```

---

## IMU Yaw Mode

### Apa itu Yaw?

Yaw adalah orientasi rotasi robot pada sumbu Z (vertikal). Pada OP3, yaw dibaca dari sensor IMU yang terintegrasi di board OpenCR (sensor ID 200).

### Cara Kerja Yaw (Modifikasi Ini)

Workspace ini menggunakan **raw yaw langsung dari OpenCR firmware**, bukan integrasi gyro.

**Mengapa raw lebih baik?**

| Aspek | Integrasi Gyro (original) | Raw OpenCR (modifikasi ini) |
|-------|--------------------------|----------------------------|
| Sumber | Hanya gyro Z | Gyro + Accelerometer + Magnetometer |
| Referensi absolut | Tidak ada | Ada (magnetometer) |
| Drift | Ya, terakumulasi seiring waktu | Minimal (sensor fusion) |
| Stabilitas jangka panjang | Buruk | Baik |
| Noise saat diam | Stabil (freeze logic) | Bisa lebih noisy |

OpenCR firmware menjalankan sensor fusion (kemungkinan Madgwick/Mahony filter) yang menggabungkan:
- **Gyro** - untuk tracking rotasi cepat
- **Accelerometer** - untuk koreksi pitch/roll
- **Magnetometer** - untuk referensi heading absolut terhadap medan magnet bumi

### Data Flow

```
OpenCR Board (sensor ID 200)
    │
    ├── Gyro X, Y, Z ──────► lowPassFilter(α=0.4) ──► /robotis/open_cr/imu (angular_velocity)
    ├── Accel X, Y, Z ─────► lowPassFilter(α=0.4) ──► /robotis/open_cr/imu (linear_acceleration)
    ├── Roll, Pitch (raw) ────────────────────────────► /robotis/open_cr/imu (orientation)
    └── Yaw (raw) ────────────────────────────────────► result_["yaw"]
                                                          │
                                                          ▼
                                        /robotis/open_cr/yaw (Float64, derajat, 0-360)
                                        /robotis/open_cr/imu (sensor_msgs/Imu, kuaternion)
```

### ROS Topics

| Topic | Tipe | Deskripsi |
|-------|------|-----------|
| `/robotis/open_cr/yaw` | `std_msgs/Float64` | Yaw dalam derajat (0-360) |
| `/robotis/open_cr/imu` | `sensor_msgs/Imu` | Data IMU lengkap (orientation, angular_velocity, linear_acceleration) |

### Cara Monitor Yaw

```bash
# Monitor yaw secara real-time
ros2 topic echo /robotis/open_cr/yaw

# Cek sekali
ros2 topic echo /robotis/open_cr/yaw --once

# Cek frequency
ros2 topic hz /robotis/open_cr/yaw
```

### Cara Monitor IMU Lengkap

```bash
# Monitor seluruh data IMU
ros2 topic echo /robotis/open_cr/imu

# Hanya orientasi (kuaternion)
ros2 topic echo /robotis/open_cr/imu --field orientation
```

### Konversi Data

**Raw value dari OpenCR**: satuan 10ths of degrees (raw 100 = 10.0 derajat)

**Publish ke `/robotis/open_cr/yaw`**:
```
yaw_deg = yaw_raw / 10.0
yaw_deg = fmod(yaw_deg, 360.0)  # wrap ke [0, 360)
```

**Publish ke `/robotis/open_cr/imu`** (orientasi kuaternion):
```
yaw_rad = yaw_raw / 10.0 * DEGREE2RADIAN
quaternion = convertRPYToQuaternion(roll_rad, pitch_rad, yaw_rad)
```

### Source Code

Modifikasi ada di `src/ROBOTIS-OP3/open_cr_module/`:

- **Header**: `include/open_cr_module/open_cr_module.h`
- **Implementasi**: `src/open_cr_module.cpp`
- **Yaw processing**: `open_cr_module.cpp:139` — satu baris:
  ```cpp
  result_["yaw"] = yaw_raw;
  ```
- **Publish yaw**: `open_cr_module.cpp:228-245`
- **Publish IMU**: `open_cr_module.cpp:261-289`

---

## Voltage Monitoring

### Deskripsi

Board OpenCR membaca voltage baterai secara periodik. Module ini menerapkan **Exponential Moving Average (EMA) filter** dengan alpha=0.4 untuk smoothing, lalu mem-publish ke ROS topic.

### Data Flow

```
OpenCR Board
    │
    └── present_voltage (raw, 0-250)
          │
          ▼
    result_["present_voltage"] = raw × 0.1  (konversi ke Volt)
          │
          ▼
    handleVoltage() — EMA filter (α=0.4)
          │
          ├── previous_volt_ = previous_volt_ × 0.6 + present_volt × 0.4
          │
          └── Publish ke /robotis/open_cr/voltage (Float32, unit: Volt)
```

### ROS Topics

| Topic | Tipe | Deskripsi |
|-------|------|-----------|
| `/robotis/open_cr/voltage` | `std_msgs/Float32` | Voltage baterai (Volt), sudah di-filter EMA |

### Warning System

- Jika voltage < 11V: publish status `STATUS_WARN` ke `/robotis/status`
- Jika voltage >= 11V: publish status `STATUS_INFO` ke `/robotis/status`

### Cara Monitor Voltage

```bash
# Monitor voltage real-time
ros2 topic echo /robotis/open_cr/voltage

# Cek sekali
ros2 topic echo /robotis/open_cr/voltage --once

# Monitor status (termasuk warning)
ros2 topic echo /robotis/status
```

### Source Code

- **Handle voltage**: `open_cr_module.cpp:343-368`
- **Publish**: `open_cr_module.cpp:233-235`

---

## Running the Robot

### Hardware (Real Robot)

```bash
# Matikan demo service default (jika aktif)
sudo systemctl stop op3_demo.service

# Jalankan robot manager
ros2 launch op3_manager op3_manager.launch.py
```

### Simulation (tanpa hardware)

```bash
# Terminal 1: Simulation manager
ros2 launch op3_manager op3_simulation.launch.py

# Terminal 2: Visualization
ros2 launch op3_bringup op3_bringup_visualization.launch.py

# Terminal 3: GUI demo
ros2 launch op3_gui_demo op3_demo.launch.py
```

### Launch Files

| Launch File | Deskripsi |
|-------------|-----------|
| `op3_manager op3_manager.launch.py` | Robot manager untuk hardware |
| `op3_manager op3_simulation.launch.py` | Robot manager untuk simulasi |
| `op3_bringup op3_bringup.launch.py` | Bringup lengkap untuk hardware |
| `op3_bringup op3_bringup_visualization.launch.py` | RViz visualization |
| `op3_gui_demo op3_demo.launch.py` | GUI demo interface |

### CLI Parameters

```bash
# Hardware mode
ros2 launch op3_manager op3_manager.launch.py device_name:=/dev/ttyUSB0 baud_rate:=2000000

# Simulation mode
ros2 launch op3_manager op3_simulation.launch.py simulation:=true simulation_robot_name:=robotis_op3
```

---

## Workspace Packages

### Core Framework

| Package | Deskripsi |
|---------|-----------|
| `robotis_controller` | Main robot controller framework |
| `robotis_device` | Hardware device interfaces |
| `robotis_framework_common` | Shared utilities |
| `robotis_math` | Kinematics & math functions |
| `DynamixelSDK` | Servo communication SDK |

### Robot Control

| Package | Deskripsi |
|---------|-----------|
| `op3_manager` | Central robot manager |
| `op3_walking_module` | Walking pattern generation |
| `op3_online_walking_module` | Real-time walking adjustments |
| `op3_balance_control` | Balance control menggunakan IMU |
| `op3_head_control_module` | Head pan/tilt control |
| `op3_action_module` | Pre-defined motion sequences |
| `op3_direct_control_module` | Direct joint control |
| `op3_tuning_module` | Parameter tuning |
| `op3_kinematics_dynamics` | Forward/inverse kinematics |
| `op3_base_module` | Base functionality |
| `open_cr_module` | OpenCR sub-controller (IMU, button, voltage) |

### Messages

| Package | Deskripsi |
|---------|-----------|
| `op3_walking_module_msgs` | Walking control messages |
| `op3_action_module_msgs` | Action sequence messages |
| `op3_ball_detector_msgs` | Ball detection messages |
| `op3_online_walking_module_msgs` | Online walking messages |
| `op3_offset_tuner_msgs` | Offset tuning messages |
| `op3_tuning_module_msgs` | Parameter tuning messages |
| `op3_camera_setting_tool_msgs` | Camera config messages |

### Demo & Tools

| Package | Deskripsi |
|---------|-----------|
| `op3_bringup` | Launch files & startup configs |
| `op3_gui_demo` | Main GUI interface |
| `op3_ball_detector` | Soccer ball detection |
| `op3_demo` | Basic demo modes |
| `op3_action_editor` | Motion sequence editor |
| `op3_offset_tuner_client/server` | Joint offset calibration |
| `op3_tuner_client` | Parameter tuning interface |
| `op3_camera_setting_tool` | Camera configuration |
| `op3_navigation` | Navigation & path planning |

### Vision & Utilities

| Package | Deskripsi |
|---------|-----------|
| `face_detection` | OpenCV face recognition |
| `usb_cam` | Camera interface |
| `ros_madplay_player` | Audio playback (madplay) |
| `ros_mpg321_player` | Audio playback (mpg321) |

---

## Hardware Specifications

### Robot OP3

| Spesifikasi | Nilai |
|-------------|-------|
| Tinggi | 510mm |
| Berat | 3.5kg (tanpa skin cover) |
| Degrees of Freedom | 20 |
| Actuator | DYNAMIXEL XM430-W350-R |

### Main Controller

| Komponen | Spesifikasi |
|----------|-------------|
| Processor | Intel NUC i3 (dual-core) |
| RAM | 8GB DDR4 |
| Storage | 250GB M.2 SSD |
| Display | HDMI + DisplayPort |

### Sub-Controller & Sensors

| Komponen | Detail |
|----------|--------|
| Sub-controller | OpenCR board |
| IMU | 3-axis Gyroscope, Accelerometer, Magnetometer |
| Camera | Logitech C920 HD Pro Webcam |
| Battery | Lipo 3-cell 11.1v 3300mA |

### Joint Configuration

```
ID  | Joint Name    | Lokasi
----|---------------|--------
1   | r_sho_pitch   | Arm kanan
2   | l_sho_pitch   | Arm kiri
3   | r_sho_roll    | Arm kanan
4   | l_sho_roll    | Arm kiri
5   | r_el          | Arm kanan
6   | l_el          | Arm kiri
7   | r_hip_yaw     | Kaki kanan
8   | l_hip_yaw     | Kaki kiri
9   | r_hip_roll    | Kaki kanan
10  | l_hip_roll    | Kaki kiri
11  | r_hip_pitch   | Kaki kanan
12  | l_hip_pitch   | Kaki kiri
13  | r_knee        | Kaki kanan
14  | l_knee        | Kaki kiri
15  | r_ank_pitch   | Kaki kanan
16  | l_ank_pitch   | Kaki kiri
17  | r_ank_roll    | Kaki kanan
18  | l_ank_roll    | Kaki kiri
19  | head_pan      | Kepala
20  | head_tilt     | Kepala
200 | open-cr       | Sub-controller (IMU/button/voltage)
```

### Communication

| Parameter | Nilai |
|-----------|-------|
| Device | `/dev/ttyUSB0` |
| Baudrate | 2,000,000 bps |
| Protocol | Dynamixel Protocol 2.0 |

---

## Troubleshooting

### GUI Demo Tidak Merespons

**Masalah**: Tombol GUI demo tidak berfungsi
**Solusi**: Pastikan `op3_manager` sudah running

```bash
# Urutan yang benar:
# 1. Start manager dulu
ros2 launch op3_manager op3_simulation.launch.py

# 2. Baru start GUI demo
ros2 launch op3_gui_demo op3_demo.launch.py
```

### Robot Tidak Muncul di RViz

**Masalah**: Model robot tidak terlihat
**Solusi**: Jalankan visualization launch file

```bash
ros2 launch op3_bringup op3_bringup_visualization.launch.py
```

### GUI Application Tidak Bisa Dibuka (WSL2)

**Masalah**: Aplikasi GUI tidak start
**Solusi**: Cek X11 forwarding

```bash
# Test GUI
xclock

# Fix display
export DISPLAY=:0.0
```

### Build Error

```bash
# Clean build
rm -rf build/ install/ log/
colcon build

# Build dengan memory terbatas
MAKEFLAGS="-j2 -l4" colcon build
```

### Sensor Tidak Terbaca

```bash
# Cek device
ls /dev/ttyUSB*

# Cek permission
sudo chmod 666 /dev/ttyUSB0

# Cek topic
ros2 topic list | grep open_cr
```

---

## Documentation

Dokumentasi lengkap ada di folder `docs/`:

| File | Deskripsi |
|------|-----------|
| `001_increase_swap.md` | Setup swap space untuk WSL2 |
| `002_cyclonedds_fix.md` | Fix ROS2 middleware |
| `003_hardware_connection_guide.md` | Hardware setup guide |
| `004_op3_troubleshooting.md` | Troubleshooting reference |
| `005_op3_simulation_guide.md` | Simulation setup |
| `006_quick_simulation_setup.md` | Quick simulation reference |
| `007_wslg_setup_guide.md` | Windows 11 WSLg setup |
| `008_op3_simulation_research_findings.md` | ROS2 Jazzy compatibility |
| `009_webots_simulation_setup_guide.md` | Webots simulation setup |
| `010_working_simulation_commands.md` | Tested commands |
| `011_wsl2_x11_forwarding_setup.md` | X11 GUI setup |
| `012_pip_installation_guide.md` | Python pip setup |
| `013_virtual_environment_setup.md` | Python venv setup |

---

## License

Apache License 2.0 - lihat `LICENSE` file untuk detail.
