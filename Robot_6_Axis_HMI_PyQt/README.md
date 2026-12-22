# AXIS / 6 — ARM-6X HMI

HMI native **PyQt5**, kinematika URDF, viewport OpenGL dari model CAD asli, dan koneksi nyata ke executable C++ SOEM. Tidak membutuhkan ROS / ROS 2.

UI mengikuti [Figma Six-Axis Robot Control](https://www.figma.com/design/2nZAa8pfePQh2STqLObQnG/Six-Axis-Robot-Control-%E2%80%94-UI-UX-Concept?node-id=6-98): shell terang, viewport gelap, inspector joint di kanan, panel preview, dialog Save dan Recall. File spesifikasi lama yang menyebut tema slate gelap tidak menggambarkan desain Figma yang tersedia saat audit.

## Menjalankan

Dari folder ini, dengan dependensi Python yang sudah terpasang:

```bash
python3 main.py
```

Aplikasi terbuka dalam **Simulation**. Mode ini menghitung FK dan preview dari joint lokal; tidak membuat telemetri EtherCAT dan tidak menjalankan controller.

Untuk memasang dependensi dalam virtual environment:

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python main.py
```

Untuk kontrol hardware dengan instalasi Python sistem / user-site:

```bash
sudo python3 main.py
```

Jika memakai virtual environment, gunakan interpreter yang sama:

```bash
sudo .venv/bin/python main.py
```

Launcher mencari user-site milik `SUDO_USER` untuk versi Python yang berjalan. Tidak ada username atau versi minor Python yang di-hardcode. Desktop tetap harus menyediakan display Qt/OpenGL yang dapat diakses oleh proses tersebut.

## Alur penggunaan

1. **Simulation:** edit target joint atau buka Cartesian / IK. `Solve IK` memuat target. `Preview` menginterpolasi model selama dua detik. Save merekam joint yang sedang ditampilkan; Recall memuat target tanpa perintah motor.
2. **Connect:** masukkan interface, misalnya `eno1`, dan konfirmasi wiring relay rem DO2 serta beban yang sudah diamankan. Connect menjalankan `../build/ethercat_servo <interface> --control`; mode ini menyiapkan bus dan membaca encoder dengan servo tetap disabled. Enable menunggu tombol Start. Program tidak membaca kondisi rem / E-stop / STO fisik.
3. **Set URDF zero:** setelah robot diam pada pose nol mekanik URDF, tetapkan encoder saat ini sebagai referensi. Referensi dihapus ketika membuat koneksi baru.
4. **Robot:** angka aktual berasal dari encoder. Tombol − / + mengirim langkah joint terbatas 1°; pelepasan tombol atau hilangnya fokus mengirim HALT. Target joint yang diketik tidak langsung dikirim. Start memerlukan semua sumbu yang sedang terhubung sudah direferensikan dan siap di-enable tanpa fault, WKC sesuai, serta telemetri segar. Commissioning 1–5 drive didukung; tidak menganggap sumbu lain sebagai feedback aktual.
5. **DO2A / DO2B:** satu pasangan output pada CN2 pin 15/16 untuk relay rem. Sebelum enable, C++ mengatur P04.04 / `0x2004:05` = 9 (BK), P04.05 / `0x2004:06` = 1 (polaritas dibalik untuk rangkaian relay pengguna), lalu memverifikasi readback. Sumber DO eksternal atau forced DI/DO yang aktif menyebabkan koneksi ditolak; pengaturan global tersebut tidak ditimpa. Status UI menunjukkan konfigurasi BK, bukan feedback fisik relay.
6. **Stop motion:** menghentikan preview dan mengirim STOP software. Tombol ini bukan E-stop fisik. Disconnect mengirim STOP dan QUIT, lalu menunggu shutdown controller.

Kecepatan adalah **RPM motor**, dengan rentang 1–150. Konversi sudut memakai gear ratio individual 200 / 150 / 100 / 50 / 50 / 50. Semua jalur STEP di backend membatasi target ke joint limit URDF dan rentang encoder signed 32-bit. Feedback yang berhenti lebih dari 500 ms memicu penghentian subprocess.

Start menggunakan **profil posisi independen per servo**, bukan planner MoveJ yang tersinkronisasi. Solusi IK menentukan endpoint; preview tidak memeriksa tabrakan atau memvalidasi lintasan fisik.

## Model dan koordinat

- Sumber: `../URDF SIMPLIFIED COLLISION/ASSEMBLY_URDF_description/urdf/ASSEMBLY_URDF.urdf`.
- Visual: `base_link.dae` serta `link_1.dae` sampai `link_6.dae`; total **378.803 triangle** dengan normal CAD asli. Shader silver dipakai untuk tampilan sesuai referensi.
- Origin, axis, mesh scale dan joint limit dibaca dari URDF. Konvensi rotasi `Rz(yaw) Ry(pitch) Rx(roll)`; koordinat internal meter/radian dan input/output mm/derajat.
- Kamera: kiri orbit, scroll zoom, tengah/kanan pan; preset Reset, Front, Top, Side.
- Seluruh file mesh dan URDF asli dipertahankan. Manifest checksum ada di `design/model_checksums.json`.
- Gambar Figma disimpan di `design/` untuk pembandingan. Viewport aplikasi merender model asli secara interaktif.

Pose disimpan secara atomik dalam `saved_poses.json`. TCP dihitung ulang dari joint; koordinat TCP dari file tidak dipercaya sebagai sumber geometri. Saat belum ada file pose, tersedia satu referensi **Home** dari nol URDF. Tidak ada waypoint pengelasan buatan yang ditampilkan sebagai hasil teaching.

## Verifikasi tanpa hardware

Dari root proyek:

```bash
PYTHONPATH=Robot_6_Axis_HMI_PyQt python3 -m unittest discover -s Robot_6_Axis_HMI_PyQt/tests -v
cmake --build build -j2
./build/dual_rotate_test
python3 tests/verify_lc10e_xml.py
python3 tests/brake_confirm_test.py
```

Tes GUI opsional dengan display Xwayland:

```bash
HMI_GUI_TEST=1 QT_QPA_PLATFORM=xcb PYOPENGL_PLATFORM=glx \
PYTHONPATH=Robot_6_Axis_HMI_PyQt \
python3 -m unittest discover -s Robot_6_Axis_HMI_PyQt/tests -v
```

Launcher normal mendukung Wayland/EGL. Override XCB/GLX di atas hanya untuk pengujian render dengan ukuran 1440×900 yang melebihi layar operator. Screenshot hasil pengujian tersedia di `design/verified_*.png`.

Temuan, perubahan dan batas verifikasi dicatat di [AUDIT.md](AUDIT.md). File `*_backup.py` lama tetap disimpan untuk riwayat; entry point aktif adalah `main.py`.

## Relay rem otomatis dan Start — alur terbaru

1. **Connect:** bus OP dan telemetri berjalan, servo tetap disabled. Tidak ada perintah enable otomatis.
2. **Set URDF zero:** hanya ketika mekanik benar-benar berada pada nol URDF dan diam. Mode commissioning 1–5 drive tetap didukung untuk sumbu terhubung; sumbu yang belum terhubung bukan feedback fisik.
3. **Pilih target → Start:** satu paket target absolut dikirim untuk semua drive yang terhubung. Controller melakukan enable CiA402, fungsi BK mengaktifkan relay, controller menunggu jeda pelepasan rem dari P02.09, kemudian mengirim setpoint PP.
4. **Stop saat Start masih menunggu:** target dibuang dan controller menonaktifkan servo melalui urutan stop/rem. Target lama tidak dijalankan setelah Stop, fault, kehilangan WKC atau timeout.
5. **Stop setelah gerak berjalan:** HALT mempertahankan servo untuk menahan posisi. **Disconnect:** menjalankan stop, disable dan jeda engage rem.

Start dapat digunakan dari standby disabled; tidak lagi mensyaratkan drive sudah operation enabled. Fault, nol yang belum ditetapkan, WKC tidak sesuai, konfigurasi BK gagal dan state controller sibuk tetap menghalangi Start. Alasan terlihat di bawah panel gerak. Jog hardware baru tersedia sesudah Start berhasil; jog tidak meng-enable servo secara diam-diam.

Untuk rangkaian yang dilaporkan pengguna (relay mati ketika Start dengan logic 0), software kini menetapkan **P04.05 / `2004:06` = 1**, mempertahankan **P04.04 / `2004:05` = 9 (BK)**, lalu memverifikasi readback. DO2A/B tetap satu pasangan terminal pin 15/16. Target perilaku fisik: relay mati saat standby, relay menarik saat Start; kontak **NO** menyalurkan 24 V ke positif rem. Ini harus diverifikasi pada rangkaian aktual.

Gunakan suplai **24 V eksternal** untuk relay/rem. DO2 maksimal **200 mA** sesuai manual; rem tidak dihubungkan langsung ke output ini. Tegangan DO2B terhadap 0 V saja tidak membuktikan koil aktif; periksa juga tegangan di antara kaki koil dan kedua kabel rem.

Konfigurasi diterapkan saat Connect dan **tidak disimpan ke EEPROM**. Kondisi drive sejak listrik pertama menyala, sebelum aplikasi Connect, mengikuti parameter yang tersimpan di drive. Jika kondisi power-on juga perlu diubah, simpan parameter pada drive setelah polaritas/wiring diverifikasi. Jangan menyamakan perbaikan software dengan verifikasi relay fisik.

Tes controller tanpa hardware:

```bash
./build/brake_output_test
./build/start_controller_test
```

Protokol Start versi 2 memakai `START_TARGETS <request_id> <rpm> <jumlah_axis> <target_raw_1> ...`. Tidak ada target otomatis saat koneksi. Binary lama ditolak untuk fungsi Start; tutup aplikasi/Disconnect dan buka kembali setelah pembaruan. Status seperti ENABLING dan BRAKE_WAIT adalah state controller, bukan sensor rem fisik.
