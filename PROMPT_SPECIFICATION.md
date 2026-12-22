# PROMPT SPESIFIKASI: SISTEM HMI KONTROL ROBOT 6-AXIS & KINEMATIKA (ETHERCAT + PYQT)

Dokumen ini berisi spesifikasi teknis lengkap, arsitektur sistem, dan instruksi prompt untuk pengembangan/penyempurnaan aplikasi HMI Robot 6-Axis Welding.

---

## 1. PROMPT MASTER (Siap Salin / Copy-Paste ke AI / Developer)

```markdown
Anda adalah Senior Robotics & Embedded Systems Engineer. Tugas Anda adalah mengembangkan dan menyempurnakan aplikasi HMI kontrol lengan robot 6-axis (Industrial Welding Robot) berbasis PyQt5 yang terhubung ke perangkat keras servo melalui EtherCAT (SOEM) dengan integrasi 3D Digital Twin real-time dan Inverse Kinematics.

### A. Lingkungan & Lokasi Kode
1. Path Proyek: `~/Documents/ArmWelding-main/Robot_6_Axis_HMI_PyQt`
2. Perintah Eksekusi: `cd ~/Documents/ArmWelding-main/Robot_6_Axis_HMI_PyQt && sudo python3 main.py`
3. Komunikasi Hardware: Binary C++ SOEM (`build/ethercat_servo eno1 --control`) dijalankan sebagai subprocess via pipe stdin/stdout di `ethercat_backend.py`.
4. Dependensi Runtime: Python 3.12, PyQt5, pyqtgraph, PyOpenGL, numpy-stl, numpy, scipy. (TIDAK MEMERLUKAN ROS/ROS 2).

### B. Spesifikasi Hardware & Rasio Gear Sumbu
Robot menggunakan 6 unit servo Lichuan LC10E (encoder 17-bit = 131.072 pulsa/putaran motor) dengan gearbox yang BERBEDA pada tiap sumbu:
- Sumbu J1 (Base Yaw): Rasio 1:200 -> 26.214.400 pulsa/putaran output (72.817,78 pulsa/°)
- Sumbu J2 (Shoulder): Rasio 1:150 -> 19.660.800 pulsa/putaran output (54.613,33 pulsa/°)
- Sumbu J3 (Elbow): Rasio 1:100 -> 13.107.200 pulsa/putaran output (36.408,89 pulsa/°)
- Sumbu J4 (Wrist 1): Rasio 1:50 -> 6.553.600 pulsa/putaran output (18.204,44 pulsa/°)
- Sumbu J5 (Wrist 2): Rasio 1:50 -> 6.553.600 pulsa/putaran output (18.204,44 pulsa/°)
- Sumbu J6 (Flange): Rasio 1:50 -> 6.553.600 pulsa/putaran output (18.204,44 pulsa/°)

Batas Sudut Mekanik Joint (dari file URDF ASSEMBLY_URDF):
- J1: Continuous (-180° s/d +180°)
- J2: -100° s/d +80° (-1.745329 s/d 1.396263 rad)
- J3: -110° s/d +55° (-1.919862 s/d 0.959931 rad)
- J4: Continuous (-180° s/d +180°)
- J5: -155° s/d +15° (-2.705260 s/d 0.261799 rad)
- J6: Continuous (-180° s/d +180°)

### C. Modul Kinematika (Forward & Inverse Kinematics)
1. Satuan Koordinat Cartesian: Milimeter (mm) untuk X, Y, Z. Derajat (°) untuk Roll, Pitch, Yaw.
2. Geometri Transformasi Homogen (4x4): Sesuai rantai kinematika URDF ASSEMBLY_URDF (origin joint dan fixed offset matriks).
3. Forward Kinematics (FK):
   - Input: Sudut joint [J1..J6] dalam derajat.
   - Output: Transformasi tiap link (T0_0 s/d T0_6) dan posisi TCP [X, Y, Z dalam mm, Roll, Pitch, Yaw dalam derajat].
4. Inverse Kinematics (IK):
   - Input: Target koordinat [X, Y, Z dalam mm] dan target orientasi opsional [Roll, Pitch, Yaw].
   - Algoritma: Damped Least Squares (Levenberg-Marquardt) berbasis Jacobian Geometri 6x6.
   - Fitur Wajib: Enforce joint limits, pencegahan singularitas (damping factor), konvergensi sub-milimeter (< 0.1 mm), dan konversi instan ke delta pulsa motor berdasarkan rasio gear individual.

### D. Viewport 3D Digital Twin (OpenGL di PyQt5)
1. Engine: Native PyQt5 + `pyqtgraph.opengl`.
2. Model: Membaca file collision mesh STL dari `URDF SIMPLIFIED COLLISION/ASSEMBLY_URDF_description/meshes/ASSEMBLY_URDF/` (`base_link_collision.stl` s/d `link_6_collision.stl`).
3. Sifat Real-Time: Posisi 3D robot di layar WAJIB mengikuti sudut aktual encoder motor dari telemetri EtherCAT (20 Hz refresh rate) dengan rendering 60 FPS.
4. Fitur Kamera: Orbit/rotasi (klik kiri), Zoom (scroll), Pan (klik tengah/kanan), dan tombol preset kamera (Reset View, Front, Top, Side).
5. Overlay: Floating label yang menampilkan koordinat TCP (X, Y, Z, R, P, Y) secara langsung di atas canvas 3D.

### E. Desain UI/UX (Mengacu pada Figma Concept)
URL Figma: https://www.figma.com/design/2nZAa8pfePQh2STqLObQnG/Six-Axis-Robot-Control-%E2%80%94-UI-UX-Concept?node-id=0-1
Tema: Dark Industrial Slate Theme (Background #0b1120, Card #131c2e, Border #1e293b, Accent Blue #38bdf8 / #0284c7, Danger #b91c1c).
Tata Letak:
1. Header Bar:
   - Identitas: "ARM-6X | INDUSTRIAL WELDING ROBOT"
   - Pill status dinamis: OFFLINE (merah), CONNECTING (oranye), OPERATIONAL (hijau dengan jumlah slave).
   - Input NIC LAN (eno1), tombol Connect, Disconnect, dan tombol STOP ALL / E-Stop.
2. Sidebar Navigasi Kiri:
   - Control / 3D Twin (Halaman Utama)
   - Pose Teaching (Waypoint Manager)
   - Telemetry & Matrix (Tabel telemetri 6-axis & log komunikasi)
   - System Specs (Informasi teknis robot)
3. Halaman Utama (Control / 3D Twin - 2 Kolom):
   - Kolom Kiri (60% lebar):
     * Viewport 3D Digital Twin OpenGL.
     * Panel "Cartesian Pose & Inverse Kinematics": Form input target X, Y, Z (mm), tombol Cartesian Jog Step (-X, +X, -Y, +Y, -Z, +Z dengan pilihan step 1, 5, 10, 50 mm), tombol "MOVE TO TARGET (IK)", dan tombol "Sync Current TCP".
   - Kolom Kanan (40% lebar):
     * 6 Baris Kontrol Sumbu (J1 s/d J6) dengan label nama & rasio gear, batas sudut, slider, spinbox numerik, dan tombol mikro-step [-] / [+].
     * Master Speed Slider (1-150 RPM) dengan tombol preset cepat (15, 25, 50, 100 RPM).
     * Tombol Utilitas: Set Nol (Tare), Reset Fault, Save Pose, dan Emergency Stop.
4. Halaman Pose Teaching:
   - Tabel pose tersimpan (Nama, Sudut J1..J6, Koordinat TCP).
   - Tombol "MOVE TO SELECTED POSE", "Delete Pose", dan dialog modal untuk menyimpan pose baru.
5. Halaman Telemetry & Matrix:
   - Tabel real-time 6 sumbu: Posisi Pulsa Motor, Putaran Output, Sudut Output (°), RPM Motor, RPM Output, Torsi (%), dan Statusword CiA402.
   - Status bus EtherCAT (WKC, Topology, State).
   - Event log viewer komunikasi live.

### F. Standar Kualitas Pengerjaan
1. Jangan membuat kode tiruan/dummy (*no AI slop*); semua rumus trigonometri dan matriks transformasi harus presisi matematis.
2. Pastikan file executable dapat dijalankan dengan `sudo python3 main.py` tanpa error import (sertakan auto-detection path user-site).
3. Seluruh kontrol harus aman terhadap perangkat keras (terapkan clamp sudut ke joint limit sebelum pulsa dikirim ke servo).
```

---

## 2. Struktur File & Peran Modul

| File | Lokasi | Peran & Deskripsi |
| :--- | :--- | :--- |
| `main.py` | `Robot_6_Axis_HMI_PyQt/` | Entry point aplikasi Qt, inisialisasi window, toolbar header, sidebar navigasi, dan timer refresh 20 Hz. |
| `ui_components.py` | `Robot_6_Axis_HMI_PyQt/` | Seluruh widget UI (ControlPage, TeachingPage, TelemetryPage, SettingsPage, SavePoseDialog, dan CSS tema gelap industri). |
| `robot_3d_widget.py` | `Robot_6_Axis_HMI_PyQt/` | Widget 3D OpenGL Digital Twin, memuat STL mesh link 0 s/d 6 dan merotasi link sesuai sudut aktual motor. |
| `kinematics.py` | `Robot_6_Axis_HMI_PyQt/` | Engine matematika: Forward Kinematics (FK), Inverse Kinematics (IK Jacobian DLS), konversi pulsa/derajat/radian per rasio gear. |
| `ethercat_backend.py` | `Robot_6_Axis_HMI_PyQt/` | Bridge komunikasi subprocess ke binary C++ `ethercat_servo`, parsing telemetri 6 sumbu, dan pengirim perintah stdin (STEP, JOG, HALT, TARE). |
| `saved_poses.json` | `Robot_6_Axis_HMI_PyQt/` | File penyimpanan titik koordinat/waypoint pose robot yang dapat dipanggil kembali. |

---

## 3. Klarifikasi Arsitektur: Mengapa TIDAK Butuh ROS?

1. **Komunikasi Bus Sudah Selesai di C++**: Driver motor Anda menggunakan SOEM (*Simple Open EtherCAT Master*) langsung ke kartu jaringan `eno1`. Komunikasi ini bersifat *low-latency* dan tidak membutuhkan arsitektur ROS Node / Topic / DDS.
2. **Kinematika Mandiri di Python**: Solusi Forward Kinematics dan Inverse Kinematics dihitung menggunakan operasi matriks murni (NumPy / SciPy). Ini berjalan dalam hitungan mikrodetik tanpa beban runtime ROS.
3. **3D Viewport Mandiri via OpenGL**: Model 3D dirender langsung oleh GPU menggunakan PyOpenGL / pyqtgraph di dalam jendela PyQt, tanpa memerlukan RViz atau robot_state_publisher ROS.
4. **Kesimpulan**: Menggunakan arsitektur native Python + C++ SOEM ini jauh lebih ringan, cepat saat booting, tidak memakan gigabytes dependensi ROS, dan sangat stabil untuk HMI industri pengelasan.
