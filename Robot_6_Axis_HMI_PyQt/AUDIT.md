# Audit dan perbaikan HMI — 21 November 2026

Audit memprioritaskan aplikasi aktif `Robot_6_Axis_HMI_PyQt`, sumber model robot, protokol subprocess, serta jalur kontrol `src/pdo_check.cpp`. Implementasi memakai PyQt5, OpenGL, NumPy dan SciPy; tidak menambahkan ROS. Ini bukan sertifikasi mesin atau pengujian gerak fisik.

## Temuan dan hasil perbaikan

| Temuan awal | Hasil perbaikan |
| --- | --- |
| README menyebut simulasi PyQt6, requirements hanya PyQt6, sedangkan entry point memakai PyQt5 dan EtherCAT nyata. | Dokumentasi dan dependensi mengikuti program aktif; Simulation dan Robot memiliki sumber state yang terpisah. |
| UI mengklaim mengikuti Figma tetapi memakai tema gelap dan struktur panel berbeda. | Mengambil context dan screenshot frame `6:98`, Save `4:410`, Recall `4:440`; menerjemahkannya menjadi layout Qt, token warna terang, font Inter/IBM Plex Mono, viewport gelap dan inspector kanan. |
| Viewport memakai STL collision yang sederhana dan fallback kotak. | Memuat tujuh visual DAE asli, 378.803 triangle dan normal CAD. Tidak mengganti mesh yang gagal dengan primitive; error model ditampilkan. |
| Rotasi RPY tidak konsisten dengan URDF; matriks FK disalin dalam bentuk pembulatan. | Origin dan axis dibaca langsung dari URDF; renderer dan FK memakai konvensi `Rz Ry Rx` yang sama. |
| Error orientasi IK dapat menjadi nol pada perbedaan 180°. Iterasi habis masih dapat dilaporkan sukses pada toleransi 10× lebih besar. | Error orientasi menggunakan log SO(3); keberhasilan mensyaratkan toleransi posisi dan orientasi yang diminta, termasuk pada evaluasi akhir. |
| Sudut hasil IK dibulatkan sebelum digunakan; pembulatan tampilan dapat merusak toleransi posisi. | Target internal menyimpan presisi hasil solver; satu desimal hanya untuk tampilan joint. |
| Edit angka / slider mengirim gerak langsung; batas joint tidak diterapkan konsisten di backend. | Edit dan Recall hanya memuat target. Execute eksplisit; seluruh jalur langkah backend memeriksa sumber state, joint limit, RPM dan rentang pulsa. |
| `sudo` bersarang, path user-site hardcoded, konfirmasi rem otomatis dilewati. | Launcher mendeteksi `SUDO_USER` dan versi Python. Backend tidak menjalankan sudo bila sudah root; memakai `sudo -n` bila diperlukan. Flag controller untuk rem hanya diberikan setelah checkbox operator disetujui. |
| WKC expected disamakan dengan WKC actual. C++ bahkan mencetak expected pada kolom actual. | C++ mencetak hasil receive aktual serta `expected_wkc` terpisah; Python membaca keduanya. READY juga mencantumkan periode siklus 4 ms yang berlaku di source. |
| `QUIT` hanya keluar dari loop parsing stdin. Command pipe EOF tidak mengakhiri kontrol. | QUIT dan EOF keluar dari loop kontrol melalui shutdown quick-stop / disable yang sudah ada. |
| Shutdown dapat menahan UI; telemetri stale tetap tampak valid. Snapshot axis berisi referensi objek bersama. | Shutdown normal asinkron, watchdog feedback 500 ms, snapshot axis disalin, thread proses dan pipe dibersihkan. |
| Tare mengubah offset tanpa memperbarui state, dan dapat memengaruhi turunan RPM. | Tare hanya saat diam dengan feedback segar; sudut langsung diperbarui. RPM dihitung dari perubahan raw encoder memakai jam monotonic. |
| Waypoint contoh berisi TCP buatan; error JSON / write ditelan. | Pose divalidasi, TCP dihitung melalui FK, file ditulis atomik, kegagalan dilaporkan; hanya referensi Home yang tersedia tanpa file teaching. |
| Label “Emergency Stop” dan status bus dapat memberi kesan feedback fisik yang tidak tersedia. | Tombol dinamai Stop motion; E-stop / STO ditampilkan sebagai tidak dilaporkan. Status terhubung hanya muncul setelah paket encoder diterima. |

## Penyesuaian terhadap Figma

Desain Figma yang terbaca memakai shell **terang**, berbeda dengan teks spesifikasi lama yang meminta dark slate. Permintaan terbaru untuk mengikuti Figma menjadi acuan visual. Screenshot asli dan hasil aplikasi disimpan di `design/`.

Navigasi mempertahankan empat fungsi yang tersedia dan diminta spesifikasi: Control, Pose library, Diagnostics, System specs. Item Programs pada konsep tidak ditambahkan sebagai halaman kosong. Koneksi NIC, penetapan nol URDF dan reset fault tetap tersedia. Indikator koneksi, E-stop, measured state dan jumlah pose memakai data yang tersedia, sehingga tidak meniru status “connected / released” atau contoh waypoint pada gambar secara palsu.

Gambar robot dalam Figma adalah referensi visual. Viewport memakai mesh asli dalam repository, memungkinkan orbit, zoom, pan dan gerak berdasarkan FK / encoder. Seluruh **15 file DAE, STL dan URDF** cocok dengan checksum sebelum audit; tidak ada geometri sumber yang diubah.

## Verifikasi

- 28 tes Python mencakup FK terhadap komposisi URDF independen, Jacobian numerik, konvensi RPY, 40 target IK terjangkau, error orientasi 180°, target di luar jangkauan, konversi gear/pulsa, clamp joint, stale/missing feedback, state CiA402, lifecycle subprocess palsu, persistence pose, dan interaksi Qt.
- Semua 40 kasus IK terjangkau pada seed tetap mencapai error posisi <0,1 mm; orientasi <0,5° ketika dibatasi. Ini adalah bukti regresi numerik untuk kasus tersebut, bukan jaminan semua target akan konvergen.
- Build C++ `cmake --build build -j2` berhasil; executable `build/ethercat_servo` diperbarui.
- `dual_rotate_test` lulus.
- `verify_lc10e_xml.py` lulus terhadap XML yang disediakan.
- `brake_confirm_test.py` lulus 32 skenario; seluruh inisialisasi EtherCAT di-mock.
- UI dirender pada 1440×900 dan 1280×800; mode kompak menampilkan keenam joint. Kamera, navigasi, Save, Recall, target IK dan preview diperiksa tanpa NIC / motor.
- Launcher Wayland/EGL dibuka tanpa kegagalan import atau OpenGL. Uji import sebagai root tidak dapat dijalankan karena `sudo -n` membutuhkan password di lingkungan ini.

## Batas yang masih berlaku

Tidak ada koneksi EtherCAT atau perintah motor fisik yang dijalankan selama audit. Mapping drive-ke-joint, arah motor, gear aktual, pose nol mekanik, brake, E-stop / STO serta perilaku stop harus diverifikasi pada mesin.

Backend C++ memakai profil posisi independen. Mengirim beberapa target bukan planner lintasan yang tersinkronisasi. IK memvalidasi endpoint secara numerik; preview tidak menghitung tabrakan, dinamika, kecepatan TCP atau lintasan las. Joint limit software bergantung pada penetapan nol yang benar dan bukan pengganti limit mekanik atau fungsi keselamatan drive.

Snapshot file aktif sebelum perubahan disimpan di `../.audit-backups/2026-11-21/`. File backup lama milik proyek tidak dihapus. Repository semula hanya melacak README; sebagian besar kode sudah berstatus untracked sebelum pekerjaan dimulai. Tidak dibuat commit otomatis.


## Tambahan: Start dan relay rem DO2 — 21 November 2026

Tombol Execute diganti menjadi **Start**, dengan fungsi menggerakkan servo ke target yang dipilih. UI menampilkan pasangan DO2A/DO2B dan status verifikasi BK. Koneksi tetap melakukan enable; Start mengirim target gerakan.

Sumber konfigurasi adalah manual lokal bab 4.3.2, 4.5.2 dan 6.2.3: CN2 pin 15/16 adalah satu output DO2, fungsi BK = 9, logic 0 mengaktifkan optocoupler. C++ mengatur `2004:05=9` / `2004:06=0` saat disabled, membaca balik hasil, dan menolak enable bila source `2004:17` atau forced mode `200D:12` tidak nol. Tidak ada override global atau toggle relay manual. Jeda release/engage dibaca dari drive; shutdown mempertahankan siklus selama jeda rem, termasuk saat SIGTERM. Connect tidak melakukan auto fault reset.

30 tes Python/Qt lulus. Build C++ dan `brake_output_test` lulus; tes tambahan memeriksa source/force, polaritas, kegagalan write/read, mismatch readback, gate Start dan perintah target. Tidak ada koneksi NIC atau pengaktifan relay fisik selama pekerjaan ini. Snapshot sebelum tambahan ini berada di `../.audit-backups/2026-11-21-relay/`.


## Pembaruan alur Start dan polaritas — 21 November 2026

Bagian ini menggantikan perilaku Connect-enable dan DO2 logic 0 pada catatan sebelumnya. Connect kini mempertahankan CW=0 di standby sambil terus mengirim telemetri. Start menerima target absolut sebagai paket atomik, menjalankan handshake enable, menunggu jeda BK dari drive, lalu mengirim setpoint PP. UI/backend tidak lagi membutuhkan servo sudah enabled untuk menekan Start; alasan blokir ditampilkan.

State machine `src/start_controller.h` dipakai langsung dalam `src/pdo_check.cpp`. Stop saat enable atau brake wait, QUIT, EOF, fault, WKC mismatch dan timeout membatalkan target. Tidak ada auto reset/enable. Jog/STEP hanya berlaku setelah Start aktif. Ack request ID dan STOP_ACK menghindari pengiriman Start ganda atau konsumsi ack lama. Dukungan commissioning parsial yang ada dipertahankan.

Pengguna melaporkan relay benar-benar mati saat Start pada rangkaian kontak NO ke positif rem. `P04.05` diubah ke **1**, fungsi BK tetap 9. Ini bukan kesimpulan dari pengukuran DO2B terhadap ground saja: pengguna juga mengonfirmasi perilaku relay. Readback dan tes diubah ke logic 1. Tidak ada penulisan EEPROM atau pengujian relay fisik.

35 tes Python/Qt lulus. Tes C++ baru menguji standby tidak pernah enable, handshake/timing rem, Stop pada setiap tahap enable, target-reached stale, target absolut, fault/WKC/timeout, reset tanpa enable serta validasi protokol. Kondisi power-on sebelum Connect masih mengikuti parameter nonvolatile drive. Backup: `../.audit-backups/2026-11-21-start-sequence/`.

## Lanjutan audit J2 dan telemetri

Setup profil PP kini berhenti sebelum OP/enable jika write/read WKC, ukuran respons atau readback parameter tidak valid. Sebelumnya hasil verifikasi diabaikan. Backend menyimpan `PROFILE_CONFIG_ERROR` untuk penjelasan kegagalan. Offset torsi kini berasal dari descriptor PDO 0x6077; offset lama +6 menunjuk bagian data posisi pada ESI yang digunakan. Nilai torsi memiliki flag validitas dan ditampilkan sebagai em dash jika data tidak tersedia/valid, termasuk dari binary lama yang belum mengirim flag. Pembacaan encoder J2 diuji tetap independen dari flag torsi.

Build terpisah dan lima tes C++ offline lulus, termasuk 56 injeksi kegagalan profil. Sebanyak 29 tes Python non-GUI dan 8 tes Qt rendered lulus. Binary diperbarui atomik saat controller tidak berjalan; aplikasi tidak dihubungkan atau dijalankan otomatis.

Pengguna melaporkan J1 bergerak dan J2 tidak. Pemeriksaan SDO awal menunjukkan slave kedua melaporkan posisi nol. Capture pasif berikutnya justru menunjukkan slave pertama nol dan slave kedua sekitar 139.114 pulsa. Urutan motor fisik terhadap nomor slave belum dikonfirmasi; tidak ada bukti paket Start dalam capture standby tersebut. Perbaikan software ini belum terbukti menyelesaikan gangguan gerak J2. Detail bukti dan kondisi koneksi terakhir ada di `../CONTEXT_HANDOFF.md`.
