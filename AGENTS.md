# Proyek Robot Arm 6-Axis Pengelasan (ARM-6X / AXIS / 6) — Panduan & Progres Antigravity

> **Instruksi untuk Antigravity Agent:** File `AGENTS.md` ini dan skill [`.agents/skills/arm6x-robot-arm/SKILL.md`](file:///home/armrobot/Documents/ArmWelding-main/.agents/skills/arm6x-robot-arm/SKILL.md) adalah referensi utama proyek ini. Baca sebelum melakukan perubahan kode. Jawab user dalam **Bahasa Indonesia secara singkat dan langsung ke inti**.

---

## 1. Tujuan Proyek (Project Goal)
Membangun sistem kontrol **Robot Arm 6-Axis Industri untuk Pengelasan (ARM-6X / AXIS / 6)** berbasis Linux yang mengintegrasikan:
1. **Master EtherCAT C++ Real-Time (`build/ethercat_servo`)** menggunakan library SOEM (`SCHED_FIFO`, siklus 4 ms) untuk mengontrol hingga 6 unit **Servo Drive Lichuan LC10E** (encoder 17-bit = 131.072 pulsa/putaran).
2. **Aplikasi HMI Native PyQt5 + OpenGL 3D Digital Twin (`Robot_6_Axis_HMI_PyQt/main.py`)** tanpa ketergantungan ROS/ROS 2, dengan model visual CAD 3D asli (`ASSEMBLY_URDF.urdf` + 7 mesh `.dae`, 378.803 segitiga) yang tersinkronisasi langsung dengan encoder robot fisik.
3. **Alur Kerja Pengelasan 4 Titik & Hand-Guiding (Free-Drive Teach)**:
   - Operator dapat melepas rem mekanik (`DO2`) tanpa torsi pengunci motor (**Mode Free-Drive / PT Mode 0% torsi**) sehingga lengan robot dapat **ditarik langsung dengan tangan** ke 4 titik kerja dan direkam posisinya dari encoder:
     - **Titik 1 (P1 — Titik Awal / Approach):** Robot bergerak ke titik awal dengan **Relay Las OFF**.
     - **Titik 2 (P2 — Mulai Las / Weld Start):** Robot bergerak ke P2 → saat sampai, **Relay Las HIDUP (`DO1 ON` = 24 V)** dan menunggu sesuai waktu **Jeda Las ON (detik)**.
     - **Titik 3 (P3 — Akhir Las / Weld End):** Robot bergerak mengelas dari P2 ke P3 dengan **RPM Las** sambil **Relay Las tetap ON** → saat sampai di P3, **Relay Las MATI (`DO1 OFF`)** dan menunggu **Jeda Las OFF (detik)**.
     - **Titik 4 (P4 — Titik Kembali / Parkir):** Robot kembali ke P4 dengan **Relay Las OFF**.

---

## 2. Status & Progres Saat Ini (Update: 14 Desember 2026)

| Komponen / Fitur | Status Saat Ini | Detail Teknis |
|---|---|---|
| **Build & Test Suite** | **LULUS 100%** | 5 binary tes C++ (`brake_output_test`, `start_controller_test`, `profile_sdo_test`, `pdo_torque_test`, `dual_rotate_test`) + 58 tes Python & GUI Qt (`test_backend`, `test_kinematics`, `test_pose_store`, `test_ui_smoke`). |
| **Koneksi Hardware & Power** | **AMAN & STABIL (6 AXIS)** | Seluruh 6 motor (`J1..J6`) pada `eno1` sudah berputar normal, PDO `1702/1B02` (15/28 B) valid, `WKC = 18/18` stabil. Auto-reset `Er.731` (`0x7305`) via `P0D.20=2 → P0D.01=1` + CiA402 `0x0080` aktif di PRE-OP, awal OP, dan `FAULT_RESET` (`src/drive_recovery.h`), serta `ER731_RESET_DONE` otomatis mewajibkan `Set URDF zero` ulang jika encoder multi-turn direset. |
| **Relay Rem Otomatis (`DO2A/DO2B`)** | **SIAP (EEPROM `P04.04=9 / BK, P04.05=1`, HARDWARE BK)** | CN2 Pin 15/16 (`DO2`) pada J1–J6, fungsi `0x2004:05 = 9 (BK)`, logika `0x2004:06 = 1` (optocoupler ON = relay OFF/mengunci saat Boot/Standby/Fault/Disconnect; optocoupler OFF = relay ON/lepas otomatis oleh sinyal `BK` drive saat Servo Enable `Start`/`Free-Drive`). Tersedia tool simpan EEPROM 1× `--provision-brake-eeprom` / tombol **`Simpan P04.04=9 & P04.05=1 ke EEPROM`** di `System specs` (`save_brake_config_eeprom`, **tidak pernah menyentuh `P02.01`**). |
| **Relay Las (`J6 DO1A/DO1B → Y7`)** | **TERUJI & BERHASIL DI HARDWARE (SLAVE 6 / J6)** | CN2 Pin 13/14 (`DO1A = +24 V`, `DO1B → Y7`, `COM = GND`, kontak **NO**) pada **Slave 6 (J6)** (`src/weld_output.h`, `weld_slave_id = 6`). Memakai kontrol resmi EtherCAT DO (`0x200D:12 = 4`, `0x60FE:02` Bit 17 + Bit 18 mirroring status rem `DO2` J6 dari `P0B.05` `0x200B:06`, `0x60FE:01`) dengan guard live `do2_brake_bit_changed` + auto-rollback. Terbukti di hardware: ON (`do_mon=0x1A->0x01`), tetap ON penuh sepanjang P2→P3, dan OFF bersih (`0x01->0x1A`, `0x200D:12=0`, `0x60FE=0`) saat P3/Stop/Fault/Exit. |
| **Mode Free-Drive (Tarik Arm)** | **SIAP DI KODE & TES** | Perintah `FREE_DRIVE 1` meng-enable servo (rem `DO2` lepas 24 V) dan mengubah mode PDO `0x6060 = 4` (PT / Contour Torque Mode) dengan target torsi `0x6071 = 0%` sambil menyalin posisi `0x6064` ke `0x607A`. `FREE_DRIVE 0` mengunci kembali di PP mode (`0x6060 = 1`). |
| **Siklus 4 Titik Las & MoveL 250 Hz CSP (`START_PATH`)** | **SIAP DI KODE & TES** | Tab **`4-PT WELD`** berisi kartu **Welding Relay Control (J6 · DO1)** (`Aktifkan Las` default OFF = Dry-Run, tombol `Las Manual`), rekam `P1..P4`, `RPM Las`, `Jeda Las ON/OFF`. Lintasan lurus **P2→P3** dan **Cartesian / IK Start** kini memakai **250 Hz CSP (`0x6060 = 8`) lewat perintah `START_PATH`** (`src/start_controller.h` `CspSettle → CspRun → CspFinish → PP Idle`) dengan waypoint rapat `5 mm` (`plan_linear_cartesian_path`, `max_steps=200`) dan profil kecepatan $C^2$ raised-cosine S-curve tersinkronisasi penuh 6 sumbu (deviasi sumbu tidak berubah `< 0,1 mm`, mulus tanpa patah-patah, `rearm_from_active` menjaga relay `Y7` tetap ON selama P2→P3). |
| **Sinkronisasi Speed, Delay & 3D** | **SUDAH DIPERBAIKI** | Simulasi 3D menghitung kecepatan sudut tiap joint secara *real-time* proporsional terhadap `RPM / GEAR_RATIOS[i]` serta menjalankan *countdown* jeda detik di P2 dan P3. Di C++, kecepatan runtime dikontrol lewat RxPDO `1702:05` (`0x607F` × `speed_ratio`, ceiling `0x6081 = 8.000.000` di PRE-OP) tanpa SDO blocking di OP. Di Robot Mode, sinyal `telemetry_signal` memperbarui 3D Digital Twin langsung setiap paket encoder tiba. |
| **Gear Ratio, Arah Putar & Titik Nol** | **J1–J6 TERKALIBRASI** | `GEAR_RATIOS = [105, 171, 100, 50, 50, 50]`, `JOINT_SIGNS = [1, -1, -1, -1, -1, 1]` (`J2–J5` terbalik) di `kinematics.py`. Offset nol encoder disimpan permanen di `zero_offsets.json` (auto-restore saat Connect jika dalam batas URDF, diperbarui lewat `Set URDF zero`) dan tombol **`Titik Nol`** otomatis menggerakkan sumbu ke `0°`. |

---

## 3. Spesifikasi Sumbu, Gear Ratio, dan Batas Sudut URDF

Encoder motor: **17-bit = 131.072 pulsa / putaran motor**.

| Sumbu | Slave | Nama Joint | Gear Ratio | Pulsa / Putaran Output | Pulsa / Derajat (`PULSES_PER_DEG`) | Batas Sudut URDF (°) |
|---|---|---|---|---|---|---|
| **J1** | 1 | Base | **1 : 105** | 13.762.560 | 38.229,333 | −180° s/d +180° (continuous, di-clamp) |
| **J2** | 2 | Shoulder | **1 : 171** | 22.413.312 | 62.259,200 | −100° s/d +80° |
| **J3** | 3 | Elbow | **1 : 100** | 13.107.200 | 36.408,889 | −110° s/d +55° |
| **J4** | 4 | Wrist 1 | **1 : 50** | 6.553.600 | 18.204,444 | −180° s/d +180° (continuous, di-clamp) |
| **J5** | 5 | Wrist 2 | **1 : 50** | 6.553.600 | 18.204,444 | −155° s/d +15° |
| **J6** | 6 | Flange | **1 : 50** | 6.553.600 | 18.204,444 | −180° s/d +180° (continuous, di-clamp) |

Pose nol URDF (`[0, 0, 0, 0, 0, 0]°`): TCP = `(637.64, 153.36, 841.73) mm`, RPY = `(−180.0°, −20.0°, 0.0°)`.

---

## 4. Aturan & Larangan Penting untuk Agent
1. **Jangan** mengubah konfigurasi rem `DO2` di `src/brake_output.h` (`P04.04 = 9 / BK`, `P04.05 = 1` tetap di EEPROM & PRE-OP) maupun menyentuh `P02.01` (`0x2002:02`) di `save_brake_config_eeprom` (`src/drive_recovery.h`).
2. **Jangan** menulis ke `0x2004:17` pada slave mana pun maupun menulis ke `0x200D:12` pada Slave 1–5 (`J1–J5`). Khusus **Slave 6 (`J6`)**, kontrol relay las memakai `0x200D:12 = 4` + `0x60FE:02` (Bit 17 `DO1` + Bit 18 mirror status `DO2` dari `P0B.05`) + `0x60FE:01` lewat `src/weld_output.h` dengan guard live `0x200B:06` (`P0B.05`) bit 2 (`DO2` rem J6) dan rollback otomatis ke `0` saat OFF.
3. **Jangan** menghapus atau melonggarkan gerbang keselamatan (`start_block_reason`, `_motion_ready`, watchdog 500 ms, pengecekan WKC, `referenced` / Set URDF zero, batas sudut URDF, dan batas `int32`).
4. **Jangan** menjalankan binary hardware dengan `sudo` atau membuka NIC `eno1` dari dalam sesi agent.
5. **Jangan** merombak desain/tema UI yang sudah disukai user (tema terang Figma + viewport 3D gelap).
6. **Selalu** jalankan build C++ dan seluruh tes C++ serta Python/GUI sebelum menyatakan pekerjaan selesai:
   ```bash
   cd /home/armrobot/Documents/ArmWelding-main
   cmake --build build -j4
   for t in brake_output_test start_controller_test profile_sdo_test pdo_torque_test dual_rotate_test; do ./build/$t || exit 1; done
   HMI_GUI_TEST=1 PYTHONPATH=Robot_6_Axis_HMI_PyQt python3 -m unittest discover -s Robot_6_Axis_HMI_PyQt/tests -p "test_*.py" -v
   ```
