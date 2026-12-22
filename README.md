# ArmWelding — ARM-6X / NEXWELD 6X (6-Axis Industrial Welding Robot Control)

Sistem kontrol **Robot Arm 6-Axis Industri untuk Pengelasan** berbasis Linux tanpa ketergantungan ROS/ROS 2, menggabungkan **Master EtherCAT C++ Real-Time (SOEM)** dan **HMI Native PyQt5 + OpenGL 3D Digital Twin**.

---

## Fitur Utama

- **Master EtherCAT Real-Time (`src/pdo_check.cpp`)** — Berjalan pada `SCHED_FIFO` dengan Distributed Clock `SYNC0` 4 ms (250 Hz) untuk mengontrol 1–6 unit servo drive **Lichuan LC10E** (encoder absolut 17-bit = 131.072 pulsa/putaran, PDO tetap `1702/1B02` 15/28 byte).
- **3D Digital Twin & HMI Native (`Robot_6_Axis_HMI_PyQt/main.py`)** — Model CAD 3D asli (`ASSEMBLY_URDF.urdf` + 7 mesh `.dae`, 378.803 segitiga) tersinkronisasi langsung dengan encoder fisik, dilengkapi mode Simulasi & Robot.
- **250 Hz CSP MoveL & IK 6-DOF (`src/start_controller.h`, `Robot_6_Axis_HMI_PyQt/kinematics.py`)** — Lintasan lurus Cartesian & pengelasan `P2→P3` dengan profil $C^2$ raised-cosine S-curve tersinkronisasi penuh 6 sumbu, Jacobian geometris DLS IK, kompensasi ujung torch, dan kalibrasi mekanis (`kinematic_calibration.json`).
- **Hand-Guiding / Free-Drive Teach (`FREE_DRIVE 1`)** — Melepas rem mekanik `DO2` dalam PT mode (`0x6060 = 4`, torsi `0x6071 = 0%`) agar lengan dapat ditarik langsung dengan tangan untuk merekam 4 titik pengelasan (`P1` Approach → `P2` Weld Start → `P3` Weld End → `P4` Parkir).
- **Kontrol Rem Otomatis (`DO2`) & Relay Las (`J6 DO1 → Y7`)** — Rem hardware `BK` (`P04.04 = 9`, `P04.05 = 1`, EEPROM-provisionable) di `src/brake_output.h` + kontrol relay las terisolasi di Slave 6 (`0x200D:12 = 4`, `0x60FE:01/02`) dengan guard live status rem `P0B.05` di `src/weld_output.h`.
- **Auto-Recovery `Er.731`** — Pemulihan otomatis error multi-turn encoder (`0x7305`) via `P0D.20 = 2 → P0D.01 = 1` + CiA402 `0x0080` di `src/drive_recovery.h`.

---

## Struktur Direktori

```text
ArmWelding/
├── src/                        # Master EtherCAT C++ (SOEM), state machine CSP/PP/PT, brake/weld/recovery
├── include/                    # Header SOEM (osal, oshw, soem)
├── tests/                      # Unit test C++ & validasi ESI XML (tanpa hardware)
├── Robot_6_Axis_HMI_PyQt/      # Aplikasi HMI PyQt5 + OpenGL 3D, FK/IK, kalibrasi, & GUI tests
├── URDF SIMPLIFIED COLLISION/  # Deskripsi URDF & mesh CAD 3D (.dae / .stl)
├── docs/                       # Manual LC-E, PDO mapping, setup SOEM, panduan troubleshooting
├── legacy/                     # Prototype GUI 3-axis lama & skrip cek ukuran PDO lama
├── CMakeLists.txt              # Konfigurasi build C++
├── LC10E V1.04.xml             # File ESI resmi Lichuan LC10E
└── setup_soem.sh               # Skrip instalasi dependensi SOEM lokal
```

---

## Spesifikasi Sumbu & Gear Ratio

| Sumbu | Slave | Joint | Gear Ratio | Pulsa / Derajat | Batas URDF (°) |
|---|---:|---|---:|---:|---|
| **J1** | 1 | Base | 1 : 105 | 38.229,333 | −180° … +180° |
| **J2** | 2 | Shoulder | 1 : 171 | 62.259,200 | −100° … +80° |
| **J3** | 3 | Elbow | 1 : 100 | 36.408,889 | −110° … +55° |
| **J4** | 4 | Wrist 1 | 1 : 50 | 18.204,444 | −180° … +180° |
| **J5** | 5 | Wrist 2 | 1 : 50 | 18.204,444 | −155° … +15° |
| **J6** | 6 | Flange | 1 : 50 | 18.204,444 | −180° … +180° |

---

## Build, Verifikasi & Menjalankan HMI

### 1. Build Master C++ & Jalankan Unit Test C++
```bash
cmake -S . -B build
cmake --build build -j4
for t in brake_output_test start_controller_test profile_sdo_test pdo_torque_test dual_rotate_test; do
  ./build/$t || exit 1
done
python3 tests/verify_lc10e_xml.py
python3 tests/brake_confirm_test.py
```

### 2. Jalankan Tes Python & GUI PyQt5
```bash
QT_QPA_PLATFORM=xcb PYOPENGL_PLATFORM=glx HMI_GUI_TEST=1 \
PYTHONPATH=Robot_6_Axis_HMI_PyQt \
python3 -m unittest discover -s Robot_6_Axis_HMI_PyQt/tests -p "test_*.py" -v
```

### 3. Jalankan Aplikasi HMI
```bash
python3 Robot_6_Axis_HMI_PyQt/main.py
```

Dokumentasi detail hardware, EtherCAT PDO, dan setup SOEM tersedia di folder [`docs/`](docs/) dan [`Robot_6_Axis_HMI_PyQt/README.md`](Robot_6_Axis_HMI_PyQt/README.md).
