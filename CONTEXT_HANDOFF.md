# Konteks & Progres Proyek ARM-6X / AXIS / 6

Tanggal pembaruan terakhir: **14 Desember 2026 (Asia/Jakarta)**.

> Lihat juga [`AGENTS.md`](file:///home/armrobot/Documents/ArmWelding-main/AGENTS.md) dan skill [`.agents/skills/arm6x-robot-arm/SKILL.md`](file:///home/armrobot/Documents/ArmWelding-main/.agents/skills/arm6x-robot-arm/SKILL.md) yang otomatis dimuat oleh Antigravity.

---

## 1. Tujuan Proyek
Sistem kontrol **Robot Arm Pengelasan 6-Axis (ARM-6X / AXIS / 6)** yang menggabungkan:
1. **Controller EtherCAT C++ Real-Time (`build/ethercat_servo`)** berbasis SOEM (siklus 4 ms, `SCHED_FIFO`) untuk menggerakkan hingga 6 unit servo **Lichuan LC10E** (mendukung pengujian bertahap 1–2 motor maupun 6 motor).
2. **HMI Native PyQt5 & 3D Digital Twin OpenGL (`Robot_6_Axis_HMI_PyQt/main.py`)** dari file CAD asli (`ASSEMBLY_URDF.urdf` + 7 file `.dae`) tanpa membutuhkan ROS/ROS 2.
3. **Skema Pengelasan 4 Titik & Mode Free-Drive (Tarik Arm dengan Tangan):**
   - **Free-Drive (`FREE_DRIVE 1`):** Mengaktifkan servo agar **relay rem `DO2` hidup (24 V, rem terlepas)**, tetapi mengubah mode drive ke **PT Mode (`0x6060 = 4`) dengan target torsi `0%` (`0x6071 = 0`)** sambil menyalin posisi aktual encoder `0x6064` ke `0x607A`. Operator dapat menarik lengan robot secara fisik ke 4 titik dan merekam sudut encoder (`Ambil P1` s/d `Ambil P4`).
   - **Siklus Otomatis 4 Titik (`Run 4-Pt Weld`):**
     1. **Titik 1 (P1 — Titik Awal):** Bergerak ke P1 dengan kecepatan Travel RPM (**Relay Las OFF**).
     2. **Titik 2 (P2 — Mulai Las):** Bergerak ke P2 → saat tiba di P2, **Relay Las HIDUP (`DO1 ON` = 24 V)** dan menunggu selama **Jeda Las ON (detik)**.
     3. **Titik 3 (P3 — Akhir Las):** Bergerak mengelas dari P2 ke P3 dengan **RPM Las** (**Relay Las tetap ON**) → saat tiba di P3, **Relay Las MATI (`DO1 OFF`)** dan menunggu **Jeda Las OFF (detik)**.
     4. **Titik 4 (P4 — Titik Kembali):** Bergerak kembali ke P4 dengan kecepatan Travel RPM (**Relay Las OFF**).

---

## 2. Progres yang Sudah Selesai & Terverifikasi

1. **Relay Rem Otomatis (`DO2A` Pin 15 / `DO2B` Pin 16) & Auto-Reset `Er.731`:**
   - Menggunakan fungsi rem hardware bawaan Lichuan di `src/brake_output.h` (`P04.04 / 0x2004:05 = 9 (BK)`, `P04.05 / 0x2004:06 = 1`): pada rangkaian relay mesin (optocoupler ON = relay OFF/mengunci), rem otomatis terkunci aman sejak booting/Standby/Fault/Disconnect dan otomatis lepas lewat sinyal `BK` drive saat Servo Enable (`Start` / `Free-Drive`).
   - Tersedia tool simpan EEPROM 1× (`--provision-brake-eeprom` / tombol **`Simpan P04.04=9 & P04.05=1 ke EEPROM`** di `System specs`, tanpa menyentuh `P02.01`).
   - Auto-reset `Er.731` (`0x7305`) via `P0D.20 = 2 → 0` + `P0D.01 = 1 → 0` + CiA402 `0x0080` berjalan otomatis di PRE-OP, awal OP, dan `FAULT_RESET` (`src/drive_recovery.h`), serta `ER731_RESET_DONE` menandai sumbu terkait agar operator melakukan `Set URDF zero` ulang jika multi-turn direset.
2. **Relay Las (`DO1A` Pin 13 = `+24 V` / `DO1B` Pin 14 → Relay Pin 7 / `Y7`, kontak NO pada Slave 6 / J6 — TERVERIFIKASI DI HARDWARE):**
   - Diimplementasikan di `src/weld_output.h` (`weld_slave_id = 6`) menggunakan kontrol EtherCAT DO resmi (`0x200D:12 = 4`, `0x60FE:02` Bit 17 + Bit 18 mirroring live `DO2` rem J6 dari `P0B.05` `0x200B:06`, `0x60FE:01`) dengan guard `do2_brake_bit_changed` + auto-rollback.
   - UI di tab **`4-PT WELD`** dilengkapi kartu **Welding Relay Control (J6 · DO1)**: checkbox pengaman **`Aktifkan Las (P2→P3 & Manual)`** (default **OFF = Dry-Run**) dan tombol **`Las Manual: OFF/ON`**.
   - Otomatis **OFF** saat startup, `START_TARGETS`/`START_PATH` dari Standby, `STOP`/`HALT`, masuk `FREE_DRIVE`, fault, WKC drop, uncheck `Aktifkan Las`, atau keluar aplikasi; tetap **ON** penuh lintas transisi `BRAKE_WAIT` re-arm dari `ACTIVE` pada segmen las P2→P3.
3. **Gear Ratio, Arah Putar (`J2–J5` Terbalik) & Titik Nol Permanen (`kinematics.py` / `zero_offsets.json`):**
   - `GEAR_RATIOS = [105.0, 171.0, 100.0, 50.0, 50.0, 50.0]` (`J1=105, J2=171, J3=100, J4–J6=50`).
   - `JOINT_SIGNS = [1, -1, -1, -1, -1, 1]` (`J2–J5` dibalik di software).
   - Offset nol encoder tersimpan permanen di `Robot_6_Axis_HMI_PyQt/zero_offsets.json` (auto-restore saat Connect jika masih dalam batas URDF, diperbarui lewat `Set URDF zero`) + tombol **`Titik Nol`** di halaman Control untuk menggerakkan robot otomatis ke `0°`.
4. **Sinkronisasi Kecepatan (RPM), Jeda (Detik), dan 3D Digital Twin:**
   - **Simulasi 3D (`ui_components.py`):** Kecepatan sudut tiap sumbu dihitung secara *real-time* proporsional terhadap `RPM / GEAR_RATIOS[i]` dan merespons perubahan slider RPM, `RPM Las (P2→P3)`, `Jeda Las ON (P2)`, serta `Jeda Las OFF (P3)` secara langsung.
   - **Robot Fisik (`src/pdo_check.cpp`, `src/start_controller.h`, `src/profile_sdo.h`):** Gerak joint-to-joint (PP mode) memakai `0x607F` di RxPDO `1702:05` + akselerasi halus (`0x6083/0x6084 = 400000`) + filter S-curve (`P05.04 = 200`, `P05.06 = 500`). Khusus lintasan lurus **P2→P3** dan **Cartesian / IK Start** pada 6 sumbu memakai **250 Hz CSP (`0x6060 = 8`) lewat perintah `START_PATH`** (`CspSettle → CspRun → CspFinish → PP Idle`) dengan waypoint rapat `5 mm` dan profil kecepatan $C^2$ raised-cosine S-curve tersinkronisasi penuh 6 sumbu (deviasi sumbu tidak berubah `< 0,1 mm`, mulus tanpa patah-patah).
   - **Real-Time Telemetry (`main.py`):** Sinyal `telemetry_signal` langsung memperbarui viewport 3D setiap paket `TELEMETRY:` tiba dari encoder.
5. **Status Pengujian Otomatis:**
   - **5 binary tes C++** (`brake_output_test`, `start_controller_test`, `profile_sdo_test`, `pdo_torque_test`, `dual_rotate_test`): **PASS 100%**.
   - **58 tes Python & GUI Qt** (`test_backend`, `test_kinematics`, `test_pose_store`, `test_ui_smoke`): **PASS 100%**.

---

## 3. Cara Menjalankan

- **Mode Simulasi (tanpa hardware):**
  ```bash
  cd /home/armrobot/Documents/ArmWelding-main/Robot_6_Axis_HMI_PyQt
  python3 main.py
  ```
- **Mode Kontrol Hardware (EtherCAT `eno1`):**
  ```bash
  cd /home/armrobot/Documents/ArmWelding-main/Robot_6_Axis_HMI_PyQt
  sudo python3 main.py
  ```

---

## 4. Langkah Berikutnya (Backlog)
- Uji fisik langsung fitur **Free-Drive (`Free-Drive (Tarik)`)** dan **Siklus 4 Titik Las (`Run 4-Pt Weld`)** beserta relay las `DO1` pada mesin.
- Verifikasi akurasi sudut fisik aktual (derajat busur vs pembacaan HMI) untuk rasio gear `J1 = 105` dan `J2 = 171`, serta penambahan bertahap motor `J3` s/d `J6`.
