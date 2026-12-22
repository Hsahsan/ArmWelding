---
name: arm6x-robot-arm
description: Pedoman WAJIB, arsitektur, tujuan, dan progres terkini proyek robot arm pengelasan 6-axis ARM-6X (ArmWelding-main). Aktifkan dan baca skill ini setiap kali menangani tugas terkait UI PyQt5, backend EtherCAT, C++ SOEM, kinematika (FK/IK), URDF, gear ratio, rem DO2, relay las DO1, Free-Drive, atau siklus gerak 4 titik.
---

# ARM-6X Robot Arm — Master Skill & Progres Proyek

> **Cara pakai (untuk agent):** Setiap kali user memberi tugas di proyek ini → (1) baca file ini, (2) patuhi §3 *Aturan & Larangan*, (3) cek §1 *Tujuan & Progres Saat Ini*, (4) kerjakan perubahan secara minimal & terukur, (5) jalankan seluruh tes di §10, (6) perbarui dokumen ini dan `AGENTS.md` bila ada perubahan arsitektur atau progres baru.

Workspace: `/home/armrobot/Documents/ArmWelding-main`  ·  Bahasa user: Indonesia (jawab singkat, langsung ke inti).

---

## 1. Tujuan Proyek & Progres Saat Ini (Update: 14 Des 2026)

### 1.1 Tujuan Utama
Mengembangkan sistem kontrol **Robot Arm 6-Axis Pengelasan (ARM-6X / AXIS / 6)** dengan:
- **Kontrol Hardware Real-Time:** Master EtherCAT C++ (`build/ethercat_servo`, SOEM, siklus 4 ms, `SCHED_FIFO`) untuk 1 s/d 6 unit servo **Lichuan LC10E** ( mendukung commissioning bertahap 1–2 motor hingga 6 motor).
- **3D Digital Twin & HMI Native:** Aplikasi PyQt5 + OpenGL (`Robot_6_Axis_HMI_PyQt/main.py`) yang menampilkan model CAD 3D asli (`ASSEMBLY_URDF.urdf` + 7 file `.dae`) secara sinkron dengan posisi aktual encoder motor maupun mode simulasi.
- **Skema Pengelasan 4 Titik dengan Hand-Guiding (Free-Drive Teach):**
  1. **Free-Drive (`FREE_DRIVE 1`):** Mengaktifkan servo (`0x0027`) agar **relay rem `DO2` hidup (24 V, rem mekanik terlepas)**, namun mengubah mode operasi ke **PT Mode (`0x6060 = 4`) dengan target torsi `0x6071 = 0%`** dan menyalin posisi encoder `0x6064` ke `0x607A`. Hasilnya: arm dapat **ditarik fisik dengan tangan** tanpa tertahan torsi motor dan tanpa *following error*, sementara encoder merekam perubahan sudut secara *live*.
  2. **Rekam 4 Titik (`Ambil P1`..`Ambil P4`):** Saat arm ditarik ke tiap posisi, operator menekan tombol ambil titik:
     - **P1 (Titik Awal):** Posisi ancang-ancang (*approach*), **Las OFF**.
     - **P2 (Titik Mulai Las):** Posisi awal pengelasan → **Relay Las DO1 ON (24 V)** + tunggu **Jeda Las ON (detik)**.
     - **P3 (Titik Akhir Las):** Bergerak dari P2 ke P3 menggunakan **RPM Las** dengan **Las tetap ON** → sampai di P3, **Relay Las DO1 OFF** + tunggu **Jeda Las OFF (detik)**.
     - **P4 (Titik Kembali):** Bergerak kembali ke posisi akhir/parkir menggunakan **Motor Speed (RPM)** dengan **Las OFF**.

### 1.2 Tabel Progres Terkini
| Area | Status | Keterangan Detail |
|---|---|---|
| **Program & Unit Test** | **Berjalan Baik (100% PASS)** | 5 tes C++ + 58 tes Python & rendered GUI Qt lulus tanpa error. |
| **Power & Koneksi J1–J6** | **Aman (6 Sumbu Teruji)** | 6 slave Lichuan LC10E terdeteksi di `eno1`, PDO 1702/1B02 (15/28 byte) valid, WKC `18/18` stabil. Auto-reset `Er.731` (`0x7305`) via `P0D.20=2 → P0D.01=1` + CiA402 `0x0080` aktif di PRE-OP, awal OP, dan `FAULT_RESET` (`src/drive_recovery.h`). |
| **Rem Otomatis DO2A/DO2B** | **Aktif (EEPROM `P04.04=9 / BK, P04.05=1`)** | CN2 Pin 15/16 (`DO2`) pada J1–J6, `0x2004:05 = 9 (BK)`, `0x2004:06 = 1` (`brake_do2_logic = 1`). Optocoupler ON = relay OFF (rem terkunci saat Boot/Standby/Fault/Disconnect); saat Servo Enable (`Start`/`Free-Drive`) sinyal hardware `BK` otomatis melepas rem. Tersedia tool EEPROM 1× (`--provision-brake-eeprom` / `System specs`, tanpa `P02.01`). |
| **Relay Las J6 DO1A/DO1B → Y7** | **Teruji & Berhasil di Hardware (Slave 6)** | CN2 Pin 13/14 (`DO1A = +24 V`, `DO1B → Y7`, `COM = GND`, kontak **NO**) pada **Slave 6 (J6)** (`src/weld_output.h`, `weld_slave_id = 6`). Memakai `0x200D:12 = 4` + `0x60FE:02` (Bit 17 `DO1` + Bit 18 mirroring live `DO2` rem J6 dari `P0B.05` `0x200B:06`) + `0x60FE:01`, dengan guard `do2_brake_bit_changed` + auto-rollback ke `0` saat OFF/Stop/Fault/Exit. Terbukti di hardware: `do_mon=0x1A->0x01` (ON) & `0x01->0x1A` (OFF). |
| **MoveL 250 Hz CSP (`START_PATH`), 4-Pt Weld & Free-Drive** | **Selesai Diimplementasikan** | State `FREE_DRIVE` (`0x6060=4`) & fase CSP (`CspSettle → CspRun → CspFinish → PP Idle`, `0x6060=8`) di `src/start_controller.h`. Tab **`4-PT WELD`** + **Cartesian / IK Start** mengirim waypoint rapat `5 mm` lewat `START_PATH` dengan profil $C^2$ raised-cosine S-curve tersinkronisasi 6 sumbu (deviasi `< 0,1 mm`, mulus tanpa patah-patah) dan mempertahankan `Y7` ON penuh dari P2→P3 (`rearm_from_active`). |
| **Sinkronisasi Speed, Delay & 3D** | **Selesai Diperbaiki** | Simulasi 3D mengikuti `RPM / GEAR_RATIOS[i]` secara *live* serta menghitung mundur `Jeda Las ON (P2)` & `Jeda Las OFF (P3)` dalam detik. Kecepatan runtime C++ dikontrol lewat `0x607F` di RxPDO `1702:05` (dengan ceiling `0x6081 = 8.000.000` di PRE-OP) tanpa SDO blocking di OP. Robot Mode memakai `telemetry_signal` langsung ke 3D viewport. |
| **Gear Ratio, Arah Putar & Titik Nol** | **J1–J6 Terkalibrasi** | `GEAR_RATIOS = [105.0, 171.0, 100.0, 50.0, 50.0, 50.0]`, `JOINT_SIGNS = [1, -1, -1, -1, -1, 1]` (`J2–J5` terbalik) di `kinematics.py`, offset nol permanen di `zero_offsets.json` (auto-restore saat Connect), dan tombol **`Titik Nol`** di halaman Control. |

---

## 2. Arsitektur & Peta File

```
UI (PyQt5 + OpenGL)  ──►  ethercat_backend.py  ──stdin/stdout pipe──►  build/ethercat_servo (C++ SOEM)  ──EtherCAT──►  Lichuan LC10E
 main.py                   (EtherCATBackend)                            src/pdo_check.cpp  (loop --control 4ms)
 ui_components.py          kinematics.py (FK/IK/pulses)                 src/start_controller.h (state machine)
 robot_3d_widget.py        robot_model.py (URDF+DAE loader)             src/brake_output.h (DO2 brake BK)
 pose_store.py             saved_poses.json                             src/weld_output.h  (DO1 weld relay)
```

### Python — `Robot_6_Axis_HMI_PyQt/`
| File | Peran |
|---|---|
| `main.py` | `MainWindow` (header, sidebar 4 halaman, status DO2 Brake / DO1 Weld, footer, tombol Stop), `ConnectDialog`, `telemetry_signal` + timer refresh **30 ms**. |
| `ui_components.py` | `ControlPage` (3D twin, tombol `Titik Nol`, panel Motion preview `Free-Drive`, `Preview`, `Start`, `Run 4-Pt Weld`; inspector tab `JOINT`, `CARTESIAN / IK`, `4-PT WELD`; slider RPM), `SavePoseDialog`, `RecallPoseDialog`, `TeachingPage`, `TelemetryPage`, `SettingsPage`. |
| `ethercat_backend.py` | `AxisData` + `EtherCATBackend`: spawn proses C++, parse stdout (`TELEMETRY`, `MOTION_STATE`, `BRAKE_AUTO_CONFIG`, `ER731_RESET_DONE`, `WELD_OUTPUT`), auto-restore & simpan `zero_offsets.json`, gerbang keselamatan, `start_target`, `set_free_drive`, `set_weld`, `step_deg`, `halt`, `tare_all`. |
| `kinematics.py` | `GEAR_RATIOS`, `JOINT_SIGNS = [1, -1, -1, -1, -1, 1]`, `PULSES_*`, `JOINT_LIMITS`, FK, Jacobian geometris 6×6, DLS IK dengan log SO(3), `deg_to_pulses`/`pulses_to_deg`. |
| `robot_model.py` | Parser URDF (`load_model`) & loader mesh COLLADA (`load_visual_mesh`). Tanpa ROS. |
| `robot_3d_widget.py` | `Robot3DWidget` (pyqtgraph.opengl), shader silver CAD, kamera preset, TCP trail. |
| `pose_store.py` | `load_saved_poses/save_poses/validate_pose` → `saved_poses.json` (atomic write, TCP dihitung dari FK). |
| `tests/` | `test_backend.py`, `test_kinematics.py`, `test_pose_store.py`, `test_ui_smoke.py` (GUI, jalankan dengan `HMI_GUI_TEST=1`). |

### C++ — Root Proyek
- `src/pdo_check.cpp`: Loop kontrol interaktif `--control` (4 ms, `SCHED_FIFO`), kecepatan runtime via RxPDO `0x607F`, auto-reset `Er.731` (PRE-OP + OP startup + `FAULT_RESET`), kontrol relay las `DO1`, parser perintah stdin, stream `TELEMETRY:` 20 Hz.
- `src/start_controller.h`: State machine deterministik (`STANDBY`, `ENABLING`, `BRAKE_WAIT`, `ACTIVE`, `FREE_DRIVE`, `STOPPING`, `BRAKE_ENGAGE`, `RESETTING`, `FAULT`).
- `src/brake_output.h`: Konfigurasi & verifikasi readback `DO2 = FunOUT.9 (BK)` dengan `P04.04 = 9` dan `P04.05 = 1` (`brake_do2_logic = 1`).
- `src/drive_recovery.h`: Helper reset `Er.731` (`P0D.20=2 → P0D.01=1`), reset alarm (`P0D.01=1`), `AsyncFaultResetWorker` (`SCHED_OTHER`), serta `save_brake_config_eeprom` (simpan `P04.04=9 & P04.05=1` via `P0C.13=1->0` tanpa menyentuh `P02.01`).
- `src/weld_output.h`: Kontrol & verifikasi readback `DO1` pada **Slave 6 (J6)** (`weld_slave_id = 6`) via EtherCAT DO (`0x200D:12 = 4`, `0x60FE:02` Bit 17 + Bit 18 mirroring live `DO2` rem J6 dari `P0B.05`, `0x60FE:01`), dengan verifikasi ketat `0x2004:17 == 0`, guard `do2_brake_bit_changed`, dan auto-rollback ke `0`.
- `src/profile_sdo.h`, `src/pdo_iomap.h`, `src/pdo_torque.h`, `src/lc10e_esi.cpp`.

---

## 3. ATURAN & LARANGAN (WAJIB)

1. **Jangan** mengubah konfigurasi rem `DO2` di `src/brake_output.h` (`P04.04 = 9 / BK`, `P04.05 = 1` tetap) atau menulis `P02.01` (`0x2002:02`) di `save_brake_config_eeprom` (`src/drive_recovery.h`).
2. **Jangan** menulis ke `0x2004:17` pada slave mana pun maupun menulis ke `0x200D:12` pada Slave 1–5 (`J1–J5`). Khusus **Slave 6 (`J6`)**, relay las memakai `0x200D:12 = 4` + `0x60FE:02` (Bit 17 `DO1` + Bit 18 mirror live `DO2`) + `0x60FE:01` melalui `set_do1_weld_output_ethercat` dengan guard live `P0B.05` (`0x200B:06`) bit 2 (`DO2` rem J6).
3. **Jangan** melonggarkan gerbang keselamatan: fresh feedback (< 500 ms), `wkc_actual == wkc_expected`, `referenced` (URDF zero), joint limit URDF, rentang `int32`, RPM 1–500, `start_protocol == 2`, konfirmasi rem, tolak saat fault.
4. **Jangan** menjalankan motor / membuka NIC (`eno1`) / memanggil `sudo ... ethercat_servo` dari agent.
5. **Jangan** membuat telemetri palsu (*no generated telemetry*). Nilai yang belum terukur harus ditampilkan `—`.
6. **Jangan** membuat edit spinbox / Recall / Solve IK langsung menggerakkan motor. Gerak fisik hanya boleh lewat tombol eksplisit (`Start`, `Run 4-Pt Weld`, `Free-Drive`, atau tombol Jog `−`/`+`).
7. **Jangan** mengubah tema/desain UI yang sudah disetujui user tanpa diminta.

---

## 4. Gear Ratio & Konversi Pulsa (`kinematics.py`)

```
PULSES_PER_REV = 131072.0
GEAR_RATIOS    = [105.0, 171.0, 100.0, 50.0, 50.0, 50.0]
```

| Joint | Slave | Nama | Gear Ratio | Pulsa / Putaran Output | Pulsa / Derajat | Batas URDF (°) |
|---|---|---|---|---|---|---|
| J1 | 1 | Base | **105** | 13.762.560 | 38.229,333 | −180 … +180 |
| J2 | 2 | Shoulder | **171** | 22.413.312 | 62.259,200 | −100 … +80 |
| J3 | 3 | Elbow | **100** | 13.107.200 | 36.408,889 | −110 … +55 |
| J4 | 4 | Wrist 1 | **50** | 6.553.600 | 18.204,444 | −180 … +180 |
| J5 | 5 | Wrist 2 | **50** | 6.553.600 | 18.204,444 | −155 … +15 |
| J6 | 6 | Flange | **50** | 6.553.600 | 18.204,444 | −180 … +180 |

---

## 5. Protokol Stdin/Stdout Backend ⇄ C++

### Perintah Stdin (`ethercat_backend.py` → `src/pdo_check.cpp`)
- `START_TARGETS <id> <rpm> <n> <t1..tn>`: Enable servo, tunggu delay rem release, lalu gerakkan `<n>` slave terhubung ke target pulsa absolut dalam PP mode (`0x6060 = 1`) dengan kecepatan `0x607F` di RxPDO `1702:05` (ceiling `0x6081 = 8.000.000` di PRE-OP; zero blocking SDO di OP).
- `FREE_DRIVE 1` / `FREE_DRIVE 0`: Masuk/keluar mode tarik tangan (enable servo agar rem DO2 lepas, `0x6060 = 4` PT mode, torsi `0x6071 = 0%`, target `0x607A` mengikuti `0x6064`).
- `BLEND_TARGETS <rpm> <n> <t1..tn>`: Pembaruan target PP *on-the-fly* saat `ACTIVE` tanpa bit Halt (`0x0100`) untuk jalur linear Cartesian `MoveL` yang mulus dengan rasio kecepatan per sumbu (`0x607F`).
- `WELD 1` / `WELD 0`: Hidupkan/matikan relay las pada **Slave 6 (J6)** CN2 Pin 13/14 (`DO1A=+24V`, `DO1B→Relay Pin 7`, kontak NO) secara non-blocking lewat `AsyncWeldWorker` (`SCHED_OTHER`). Membutuhkan 6 slave terhubung; diizinkan `1` saat state `STANDBY` (Manual Weld) atau `ACTIVE` (4-Pt Weld).
- `STEP <slave> <delta_pulsa> <rpm>`: Langkah relatif terbatas (jog 1°).
- `STOP` / `HALT <slave>`: Hentikan gerak + matikan relay las (`WELD 0`).
- `SET_RPM <rpm>` · `FAULT_RESET` · `QUIT`.

### Perintah Build & Verifikasi Wajib (§10)
```bash
cd /home/armrobot/Documents/ArmWelding-main
cmake --build build -j4
for t in brake_output_test start_controller_test profile_sdo_test pdo_torque_test dual_rotate_test; do ./build/$t || exit 1; done
HMI_GUI_TEST=1 PYTHONPATH=Robot_6_Axis_HMI_PyQt python3 -m unittest discover -s Robot_6_Axis_HMI_PyQt/tests -p "test_*.py" -v
```
