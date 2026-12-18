<p align="center">
  <img src="assets/header.svg" alt="SAUVAC 2027 TERU UBB" width="100%">
</p>

<p align="center">
  <img src="assets/logo-ubb.png" alt="Logo Universitas Bangka Belitung" height="110">
  &nbsp;&nbsp;&nbsp;
  <img src="https://img.shields.io/badge/TEKNIK_ELEKTRO-Universitas_Bangka_Belitung-1D4ED8?style=for-the-badge&logoColor=white" alt="Teknik Elektro UBB">
</p>

<p align="center">
  <img src="https://img.shields.io/badge/Platform-Raspberry_Pi_Pico_W-C51A4A?style=for-the-badge&logo=raspberrypi&logoColor=white" alt="Raspberry Pi Pico W">
  <img src="https://img.shields.io/badge/Bluetooth-LE-0082FC?style=for-the-badge&logo=bluetooth&logoColor=white" alt="Bluetooth LE">
  <img src="https://img.shields.io/badge/Thruster-6x_ESC-C2410C?style=for-the-badge" alt="6 Thruster">
  <img src="https://img.shields.io/badge/Parameter-87-1C1917?style=for-the-badge" alt="87 Parameter">
  <img src="https://img.shields.io/badge/Status-Uji_Air-16A34A?style=for-the-badge" alt="Status Uji Air">
</p>

<p align="center">
  <img src="https://readme-typing-svg.demolab.com?font=Fira+Code&size=20&duration=2600&pause=900&color=C2410C&center=true&vCenter=true&width=760&lines=Menyelam+%C2%B7+Maju+Lurus+%C2%B7+Putar+180%C2%B0+%C2%B7+Kembali;Satu+firmware%2C+badan+tertutup%2C+setting+lewat+HP;Radio+mati+saat+menyelam%2C+log+diunduh+sesudah+naik" alt="Animasi teks SAUVAC">
</p>

# SAUVAC 2027 — TERU UBB

**Autonomous Underwater Vehicle** tim TERU Universitas Bangka Belitung untuk
Singapore AUV Challenge 2027. Satu firmware di Raspberry Pi Pico W, badan
robot tertutup rapat, dan seluruh tuning dilakukan lewat aplikasi HP dengan
Bluetooth LE — tanpa membuka hull, tanpa kabel, tanpa Wi-Fi.

---

## Tampilan Aplikasi

<p align="center">
  <img src="assets/app-demo.gif" alt="Demo aplikasi SAUVAC" width="270">
</p>

<p align="center">
  <img src="assets/app-robot.png" alt="Halaman Robot" width="240">
  <img src="assets/app-misi.png" alt="Halaman Misi" width="240">
  <img src="assets/app-tes.png" alt="Halaman Tes Motor" width="240">
</p>

<p align="center"><sub>Halaman Robot · Misi · Tes Motor — telemetri langsung, sketsa jalur tampak atas, dan status thruster T1–T6.</sub></p>

---

## Fitur Utama

| Fitur | Keterangan |
|---|---|
| **87 parameter terpadu** | PID, thruster, kalibrasi, failsafe, autorun — semua diubah dari HP, tampil sesudah dibaca balik dari robot |
| **Misi JSON** | Maksimum 32 langkah: menyelam, maju, mundur, geser, putar, diam, naik, dengan target kedalaman per langkah |
| **Autorun** | Mengapung → hitung mundur → tare kedalaman, level, dan bias gyro otomatis → misi otonom |
| **Mode Tes** | Tes per thruster, Tes Semua Motor, dan tes arah gerakan. Maksimum 2 detik, lepas tombol berhenti |
| **Log kotak hitam** | Kedalaman, roll, pitch, laju yaw, pulsa thruster, dan sebab abort direkam selama menyelam |
| **Keselamatan** | Watchdog, timeout I2C, abort kedalaman/kemiringan/durasi, limit daya, trim dijepit limit |
| **Pairing PIN 0000** | Bonding Bluetooth LE, satu HP aktif, ESC berbunyi saat pairing berhasil |

---

## Aplikasi Android Bisa Apa Saja

Aplikasi **Sauvac Teru** adalah panel kendali lengkap robot dari HP.
Aplikasi tidak menyimpan kebenaran sendiri: semua nilai tampil sesudah
dibaca balik dari robot, dan keadaan kosong ditampilkan sebagai kosong.

### Halaman Robot

- Memindai dan menyambungkan robot berawalan `SAUVAC-` lewat Bluetooth LE
- Pairing PIN tim **0000** (passkey BLE `000000`), bonding tersimpan
- Telemetri langsung: kedalaman MS5803, target kedalaman, roll, pitch,
  laju yaw, tegangan baterai, dan sebab abort terakhir
- Tombol **STOP DARURAT** yang terkonfirmasi robot
- Kalibrasi Permukaan, Kalibrasi Level, dan Kalibrasi Gyro
- Operasi Autorun dengan konfirmasi dua langkah dan hitung mundur robot
- Pembaruan firmware dari berkas, hanya saat disarmed, firmware lama
  tetap aktif bila transfer atau CRC32 gagal

### Halaman Parameter

- **87 parameter** dibangun otomatis dari daftar firmware, berkelompok:
  Keselamatan, PID Kedalaman, PID Roll, PID Pitch, Gerak, Thruster
  T1–T6, ESC, Trim Pasangan, Kalibrasi, Autorun, Mode Tes, dan Pairing
- Pencarian nama atau label parameter
- Slider dan kotak angka yang selalu sinkron, lengkap dengan rentang
  aman, satuan, dan penjelasan tiap parameter
- Alur aman: ubah nilai menjadi pending, lalu Terapkan atau Simpan;
  penanda belum disimpan hilang sesudah terbaca balik dari robot
- Profil bernama: simpan kumpulan setting, terapkan, ekspor dan impor
  JSON untuk dibagikan ke HP anggota tim lain
- Dua batas daya terpisah: Limit Daya untuk misi dan Daya Mode Tes
  untuk tes motor

### Halaman Misi

- Menyusun jalur langkah demi langkah: menyelam, naik, maju, mundur,
  geser kiri/kanan, putar kiri/kanan, dan diam melayang
- Tiap langkah punya daya, durasi, target kedalaman, dan mask motor
  T1–T6 yang bisa dinyalakan atau dimatikan
- Penimpaan parameter per langkah: Kp/Ki/Kd kedalaman, bias daya
  apung, dan redaman putar khusus langkah itu
- Sketsa jalur tampak atas dengan perkiraan jarak dan sudut dari
  faktor kalibrasi, diberi label perkiraan bukan posisi pasti
- Pemeriksaan sebelum kirim: misi kosong, langkah terakhir wajib
  Naik, target tidak melewati kedalaman kolam, dan langkah bertarget
  kedalaman wajib memakai thruster vertikal
- Kirim ke robot lalu baca balik untuk memastikan misi di robot sama
- Simpan lokal, buka misi tersimpan, dan buat misi baru

### Halaman Tes

- Peringatan keselamatan baling-baling sebelum Mode Tes terbuka
- Posisi dan status thruster T1–T6 tampak atas dan tampak samping
- **Tes Semua Motor** berurutan otomatis dengan penanda motor aktif
- Tes motor individu: tahan tombol maju atau mundur, lepas berhenti,
  pulsa ESC tampil langsung
- Tandai arah tiap motor Benar atau Salah sebagai daftar periksa
- Tes arah gerakan memakai mixer misi: menyelam, naik, maju, mundur,
  geser, dan putar
- Daya tes dibatasi Daya Mode Tes dan Limit Daya, maksimum 2 detik,
  koneksi putus semua thruster netral
- Simpan hasil tes bertanggal dan lihat riwayat daftar periksa

### Halaman Laporan

- Daftar log misi di robot dan unduh log kotak hitam sesudah robot naik
- Kemajuan unduhan dari potongan yang diakui robot, diverifikasi CRC32
- Ringkasan misi: durasi, kedalaman maksimum, langkah selesai, dan
  sebab abort
- Grafik kedalaman target lawan asli, roll, pitch, dan laju yaw
- Log tersimpan lokal di HP untuk dibuka lagi tanpa robot
- Ekspor CSV untuk dianalisa bersama tim

### Lainnya

- Tema terang dan gelap
- Bekerja penuh offline, tanpa akun dan tanpa internet
- Satu HP aktif pada satu waktu, HP anggota lain boleh bonding bergantian
- Nilai lama ditandai tidak berlaku saat koneksi putus, tidak ada data
  palsu yang tampil seolah data robot

---

## Fungsi Setiap Parameter

87 parameter firmware, dikelompokkan seperti tampil di aplikasi. Kelas ubah: **LIVE** bisa diubah kapan saja, **IDLE_ONLY** hanya saat servis disarmed, **REBOOT** berlaku sesudah robot dinyalakan ulang, **READONLY** hanya informasi.


### Keselamatan (7)

| Parameter | Fungsi | Rentang | Bawaan | Kelas |
|---|---|---|---|---|
| **Limit Daya** `power_limit` | Batas daya maksimum semua thruster. | 1–100 % | 25 % | LIVE |
| **Batas Kedalaman Abort** `max_depth_cm` | Robot abort bila lebih dalam dari ini. | 20–1000 cm | 200 cm | IDLE_ONLY |
| **Batas Kemiringan Abort** `max_tilt_deg` | Robot abort bila miring melewati ini. | 15–85 deg | 60 deg | IDLE_ONLY |
| **Batas Total Misi** `max_mission_sec` | Misi abort bila berjalan lebih lama dari ini. | 10–3600 detik | 600 detik | IDLE_ONLY |
| **Tegangan Baterai Minimum** `battery_min_v` | 0 berarti cek baterai mati sampai jalur ukurnya terverifikasi. | 0–30 V | 0 V | IDLE_ONLY |
| **Aksi Saat Abort** `abort_action` | Yang dilakukan robot sesudah abort. | 0–1 | 0 | IDLE_ONLY |
| **Kedalaman Kolam Lokasi** `pool_depth_cm` | Target misi tidak boleh melewati kedalaman kolam. | 20–1000 cm | 200 cm | IDLE_ONLY |

### PID Kedalaman (3)

| Parameter | Fungsi | Rentang | Bawaan | Kelas |
|---|---|---|---|---|
| **Kp Kedalaman** `pid_depth_kp` | Koreksi dari error kedalaman sekarang. | 0–5 | 0.6 | LIVE |
| **Ki Kedalaman** `pid_depth_ki` | Tabungan error kedalaman lama. | 0–5 | 0 | LIVE |
| **Kd Kedalaman** `pid_depth_kd` | Rem antisipasi perubahan kedalaman. | 0–5 | 0.015 | LIVE |

### PID Roll (3)

| Parameter | Fungsi | Rentang | Bawaan | Kelas |
|---|---|---|---|---|
| **Kp Roll** `pid_roll_kp` | Koreksi dari error roll sekarang. | 0–5 | 0.8 | LIVE |
| **Ki Roll** `pid_roll_ki` | Tabungan error roll lama. | 0–5 | 0 | LIVE |
| **Kd Roll** `pid_roll_kd` | Rem antisipasi perubahan roll. | 0–5 | 0.008 | LIVE |

### PID Pitch (3)

| Parameter | Fungsi | Rentang | Bawaan | Kelas |
|---|---|---|---|---|
| **Kp Pitch** `pid_pitch_kp` | Koreksi dari error pitch sekarang. Pitch hanya-baca sampai otoritas thruster terverifikasi fisik. | 0–5 | 0.8 | READONLY |
| **Ki Pitch** `pid_pitch_ki` | Tabungan error pitch lama. Pitch hanya-baca sampai otoritas thruster terverifikasi fisik. | 0–5 | 0 | READONLY |
| **Kd Pitch** `pid_pitch_kd` | Rem antisipasi perubahan pitch. Pitch hanya-baca sampai otoritas thruster terverifikasi fisik. | 0–5 | 0.008 | READONLY |

### Gerak (10)

| Parameter | Fungsi | Rentang | Bawaan | Kelas |
|---|---|---|---|---|
| **Redaman Putar (Gyro Z)** `yaw_damp_kp` | Meredam putaran liar. Bukan penahan arah, robot belum punya kompas. | 0–5 | 0.3 | LIVE |
| **Batas Laju Putar** `yaw_rate_max` | Laju putar lunak maksimum. | 5–360 deg/detik | 60 deg/detik | LIVE |
| **Bias Daya Apung** `buoyancy_bias` | Daya heave tetap melawan sisa berat atau apung robot. | -50–50 % | 0 % | LIVE |
| **Toleransi Target Kedalaman** `depth_tolerance_cm` | Target dianggap tercapai dalam jarak ini. | 1–50 cm | 5 cm | LIVE |
| **Ramp Thruster** `ramp_percent_sec` | Kecepatan perubahan daya thruster. 0 berarti tanpa ramp. | 0–1000 %/detik | 120 %/detik | LIVE |
| **Batas Integral Kedalaman** `integral_limit_depth` | Anti-windup integral PID kedalaman. | 0–500 | 50 | LIVE |
| **Batas Integral Roll** `integral_limit_roll` | Anti-windup integral PID roll. | 0–500 | 30 | LIVE |
| **Zona Mati Keluaran PID** `pid_deadband` | Keluaran PID sekecil ini dianggap nol agar tidak berosilasi. | 0–10 % | 0.5 % | LIVE |
| **Target Trim Roll** `roll_trim_target` | Kemiringan roll yang dijaga PID. | -30–30 deg | 0 deg | LIVE |
| **Target Trim Pitch** `pitch_trim_target` | Hanya-baca sampai pitch terverifikasi fisik. | -30–30 deg | 0 deg | READONLY |

### Thruster T1 (6)

| Parameter | Fungsi | Rentang | Bawaan | Kelas |
|---|---|---|---|---|
| **Pin T1** `t1_pin` | Pin PWM thruster. Berlaku setelah restart. | 2–22 GP | 2 GP | REBOOT |
| **Pulsa Min T1** `t1_pulse_min` | Pulsa ESC minimum. | 800–1400 us | 1000 us | IDLE_ONLY |
| **Pulsa Netral T1** `t1_pulse_neutral` | Pulsa ESC netral atau berhenti. | 1400–1600 us | 1500 us | IDLE_ONLY |
| **Pulsa Max T1** `t1_pulse_max` | Pulsa ESC maksimum. | 1600–2200 us | 2000 us | IDLE_ONLY |
| **Reverse T1** `t1_reverse` | Balik arah putar thruster ini. | 0–1 | 1 | IDLE_ONLY |
| **Trim T1** `t1_trim` | Pengali kekuatan thruster ini, tetap dijepit limit daya. | 0.1–2.5 x | 1 x | IDLE_ONLY |

### Thruster T2 (6)

| Parameter | Fungsi | Rentang | Bawaan | Kelas |
|---|---|---|---|---|
| **Pin T2** `t2_pin` | Pin PWM thruster. Berlaku setelah restart. | 2–22 GP | 3 GP | REBOOT |
| **Pulsa Min T2** `t2_pulse_min` | Pulsa ESC minimum. | 800–1400 us | 1000 us | IDLE_ONLY |
| **Pulsa Netral T2** `t2_pulse_neutral` | Pulsa ESC netral atau berhenti. | 1400–1600 us | 1500 us | IDLE_ONLY |
| **Pulsa Max T2** `t2_pulse_max` | Pulsa ESC maksimum. | 1600–2200 us | 2000 us | IDLE_ONLY |
| **Reverse T2** `t2_reverse` | Balik arah putar thruster ini. | 0–1 | 1 | IDLE_ONLY |
| **Trim T2** `t2_trim` | Pengali kekuatan thruster ini, tetap dijepit limit daya. | 0.1–2.5 x | 1 x | IDLE_ONLY |

### Thruster T3 (6)

| Parameter | Fungsi | Rentang | Bawaan | Kelas |
|---|---|---|---|---|
| **Pin T3** `t3_pin` | Pin PWM thruster. Berlaku setelah restart. | 2–22 GP | 4 GP | REBOOT |
| **Pulsa Min T3** `t3_pulse_min` | Pulsa ESC minimum. | 800–1400 us | 1000 us | IDLE_ONLY |
| **Pulsa Netral T3** `t3_pulse_neutral` | Pulsa ESC netral atau berhenti. | 1400–1600 us | 1500 us | IDLE_ONLY |
| **Pulsa Max T3** `t3_pulse_max` | Pulsa ESC maksimum. | 1600–2200 us | 2000 us | IDLE_ONLY |
| **Reverse T3** `t3_reverse` | Balik arah putar thruster ini. | 0–1 | 0 | IDLE_ONLY |
| **Trim T3** `t3_trim` | Pengali kekuatan thruster ini, tetap dijepit limit daya. | 0.1–2.5 x | 1 x | IDLE_ONLY |

### Thruster T4 (6)

| Parameter | Fungsi | Rentang | Bawaan | Kelas |
|---|---|---|---|---|
| **Pin T4** `t4_pin` | Pin PWM thruster. Berlaku setelah restart. | 2–22 GP | 5 GP | REBOOT |
| **Pulsa Min T4** `t4_pulse_min` | Pulsa ESC minimum. | 800–1400 us | 1000 us | IDLE_ONLY |
| **Pulsa Netral T4** `t4_pulse_neutral` | Pulsa ESC netral atau berhenti. | 1400–1600 us | 1500 us | IDLE_ONLY |
| **Pulsa Max T4** `t4_pulse_max` | Pulsa ESC maksimum. | 1600–2200 us | 2000 us | IDLE_ONLY |
| **Reverse T4** `t4_reverse` | Balik arah putar thruster ini. | 0–1 | 0 | IDLE_ONLY |
| **Trim T4** `t4_trim` | Pengali kekuatan thruster ini, tetap dijepit limit daya. | 0.1–2.5 x | 1 x | IDLE_ONLY |

### Thruster T5 (6)

| Parameter | Fungsi | Rentang | Bawaan | Kelas |
|---|---|---|---|---|
| **Pin T5** `t5_pin` | Pin PWM thruster. Berlaku setelah restart. | 2–22 GP | 6 GP | REBOOT |
| **Pulsa Min T5** `t5_pulse_min` | Pulsa ESC minimum. | 800–1400 us | 1000 us | IDLE_ONLY |
| **Pulsa Netral T5** `t5_pulse_neutral` | Pulsa ESC netral atau berhenti. | 1400–1600 us | 1500 us | IDLE_ONLY |
| **Pulsa Max T5** `t5_pulse_max` | Pulsa ESC maksimum. | 1600–2200 us | 2000 us | IDLE_ONLY |
| **Reverse T5** `t5_reverse` | Balik arah putar thruster ini. | 0–1 | 0 | IDLE_ONLY |
| **Trim T5** `t5_trim` | Pengali kekuatan thruster ini, tetap dijepit limit daya. | 0.1–2.5 x | 1 x | IDLE_ONLY |

### Thruster T6 (6)

| Parameter | Fungsi | Rentang | Bawaan | Kelas |
|---|---|---|---|---|
| **Pin T6** `t6_pin` | Pin PWM thruster. Berlaku setelah restart. | 2–22 GP | 7 GP | REBOOT |
| **Pulsa Min T6** `t6_pulse_min` | Pulsa ESC minimum. | 800–1400 us | 1000 us | IDLE_ONLY |
| **Pulsa Netral T6** `t6_pulse_neutral` | Pulsa ESC netral atau berhenti. | 1400–1600 us | 1500 us | IDLE_ONLY |
| **Pulsa Max T6** `t6_pulse_max` | Pulsa ESC maksimum. | 1600–2200 us | 2000 us | IDLE_ONLY |
| **Reverse T6** `t6_reverse` | Balik arah putar thruster ini. | 0–1 | 1 | IDLE_ONLY |
| **Trim T6** `t6_trim` | Pengali kekuatan thruster ini, tetap dijepit limit daya. | 0.1–2.5 x | 1 x | IDLE_ONLY |

### ESC (1)

| Parameter | Fungsi | Rentang | Bawaan | Kelas |
|---|---|---|---|---|
| **Deadband ESC** `esc_deadband_us` | Lebar zona mati ESC di sekitar netral. | 0–80 us | 25 us | IDLE_ONLY |

### Trim Pasangan (2)

| Parameter | Fungsi | Rentang | Bawaan | Kelas |
|---|---|---|---|---|
| **Trim Horizontal Kiri-Kanan** `diff_horiz_trim` | Keseimbangan thruster kiri lawan kanan. | -20–20 % | 0 % | LIVE |
| **Trim Vertikal T5-T6** `diff_vert_trim` | Keseimbangan thruster vertikal T5 lawan T6. | -20–20 % | 0 % | LIVE |

### Kalibrasi (5)

| Parameter | Fungsi | Rentang | Bawaan | Kelas |
|---|---|---|---|---|
| **Offset Pitch** `pitch_offset` | Hasil kalibrasi level, diubah lewat tombol kalibrasi. | -90–90 deg | 0 deg | READONLY |
| **Offset Roll** `roll_offset` | Hasil kalibrasi level, diubah lewat tombol kalibrasi. | -90–90 deg | 0 deg | READONLY |
| **Tekanan Nol Kedalaman** `depth_zero_mbar` | Hasil tare permukaan, diubah lewat tombol kalibrasi. | 500–2000 mbar | 1013.25 mbar | READONLY |
| **Densitas Air** `water_density` | Air tawar 1000, air laut sekitar 1025. | 800–1200 kg/m3 | 1000 kg/m3 | IDLE_ONLY |
| **Offset Posisi Sensor Kedalaman** `depth_sensor_offset_cm` | Kedalaman sensor saat robot mengapung. | -50–50 cm | 0 cm | IDLE_ONLY |

### Autorun (6)

| Parameter | Fungsi | Rentang | Bawaan | Kelas |
|---|---|---|---|---|
| **Autorun** `autorun_enabled` | Misi jalan sendiri sesudah robot diletakkan mengapung. | 0–1 | 0 | IDLE_ONLY |
| **Jeda Hitung Mundur** `autorun_delay_sec` | Waktu melepas robot sebelum tare dan misi. | 3–60 detik | 10 detik | IDLE_ONLY |
| **Waktu Tare Kedalaman** `autorun_tare_sec` | Tare dilakukan pada sisa hitung mundur ini. | 1–60 detik | 3 detik | IDLE_ONLY |
| **Waktu Tare Level** `autorun_level_sec` | Level IMU dilakukan pada sisa hitung mundur ini. | 1–60 detik | 2 detik | IDLE_ONLY |
| **Tare Kedalaman Saat Hidup** `auto_depth_tare_boot` | Tare stabil otomatis sesudah robot dihidupkan. | 0–1 | 0 | IDLE_ONLY |
| **Level IMU Saat Hidup** `auto_imu_level_boot` | Level stabil otomatis sesudah robot dihidupkan. | 0–1 | 0 | IDLE_ONLY |

### Sensor (5)

| Parameter | Fungsi | Rentang | Bawaan | Kelas |
|---|---|---|---|---|
| **Tau Filter Sikap** `attitude_tau_sec` | Konstanta waktu complementary filter MPU-6050. | 0.05–5 detik | 0.5 detik | LIVE |
| **Tau Filter Tekanan** `pressure_tau_sec` | Konstanta waktu filter tekanan MS5803. 0 berarti mati. | 0–5 detik | 0.15 detik | LIVE |
| **Varian MS5803** `ms5803_variant` | Wajib cocok dengan modul fisik tim. | 0–2 | 0 | REBOOT |
| **Ambang Permukaan** `surface_threshold_cm` | Di bawah ini robot dianggap di permukaan. | 2–100 cm | 10 cm | IDLE_ONLY |
| **Ambang Menyelam** `dive_threshold_cm` | Di atas ini robot dianggap menyelam. | 3–200 cm | 20 cm | IDLE_ONLY |

### Mode Tes (2)

| Parameter | Fungsi | Rentang | Bawaan | Kelas |
|---|---|---|---|---|
| **Daya Mode Tes** `test_power_percent` | Batas daya tes motor di aplikasi. | 1–50 % | 15 % | IDLE_ONLY |
| **Durasi Mode Tes** `test_duration_ms` | Durasi maksimum satu tes motor. | 100–2000 ms | 2000 ms | IDLE_ONLY |

### Pairing (4)

| Parameter | Fungsi | Rentang | Bawaan | Kelas |
|---|---|---|---|---|
| **PIN Pairing Bluetooth** `ble_pin` | Empat digit yang diingat anggota. Bawaan 0000. | 0–9999 | 0 | IDLE_ONLY |
| **Bunyi ESC Pairing** `esc_beep_enabled` | ESC berbunyi saat pairing, putus, dan abort. | 0–1 | 1 | IDLE_ONLY |
| **Laju Telemetri** `telemetry_hz` | Laju kirim telemetri ke aplikasi. | 1–20 Hz | 5 Hz | LIVE |
| **Laju Catat Log** `log_hz` | Laju perekaman log kotak hitam saat misi. | 1–20 Hz | 10 Hz | IDLE_ONLY |

---

## Cara Kerja

```mermaid
flowchart LR
    A[Hidupkan Robot] --> B[Mode Servis<br/>Bluetooth Menyala]
    B --> C[Sambungkan HP<br/>PIN 0000]
    C --> D[Atur Parameter<br/>dan Misi]
    D --> E[Mengapung<br/>Hitung Mundur]
    E --> F[Tare Otomatis<br/>Kedalaman · Level · Gyro]
    F --> G[Misi Otonom<br/>Radio Mati]
    G --> H[Naik ke Permukaan]
    H --> I[Unduh Log<br/>dan Laporan]
    I --> B
```

> Bluetooth tidak menembus air. Tuning hanya saat robot di darat atau
> mengapung dengan antena di atas air. Saat menyelam robot sepenuhnya
> otonom dan merekam log untuk diunduh sesudah naik.

---

## Hardware

| Komponen | Detail |
|---|---|
| Controller | Raspberry Pi Pico W (RP2040) |
| Thruster | 6x ESC, pin GP2–GP7 (T1–T6) |
| IMU | MPU-6050, I2C GP26/GP27, DLPF 44 Hz |
| Sensor kedalaman | MS5803, tekanan permukaan ditare saat mengapung |
| Loop kontrol | 50 Hz |
| Penyimpanan | LittleFS: `jalur.json`, parameter, log misi |
| Daya | Baterai mandiri, maksimum 24 VDC, tanpa tether |

---

## Struktur Repo

```text
SAUVAC-2027-TERU-UBB/
├── src/                  Source firmware Pico W
│   ├── main.cpp          Program utama dan mesin keadaan
│   ├── ble_app.cpp       Bluetooth LE dan protokol aplikasi
│   ├── params.cpp        Registri 87 parameter
│   ├── sensors.cpp       MPU-6050 dan MS5803
│   ├── mission.cpp       Jalur misi JSON
│   ├── blackbox.cpp      Log kotak hitam
│   └── config.h          Nilai bawaan dan mixer thruster
├── firmware/             Firmware siap flash (.uf2)
├── aplikasi/             Aplikasi Android (.apk)
├── android-config/       Source aplikasi Android
├── assets/               Gambar dan animasi README
├── jalur.json            Misi bawaan: selam, maju, putar, kembali, naik
└── platformio.ini        Konfigurasi build
```

---

## Mulai Cepat

### Flash firmware

1. Tahan tombol **BOOTSEL** di Pico W, colok USB, lepas tombol.
2. Salin `firmware/SAUVAC-Bluetooth-firmware-v5.uf2` ke drive **RPI-RP2**.
3. Robot menyala dalam mode Servis dan mengiklankan `SAUVAC-TERU01`.

### Sambungkan aplikasi

1. Pasang `aplikasi/Sauvac-Teru-1.0.apk` di HP Android.
2. Nyalakan Bluetooth dan Lokasi, buka aplikasi, tekan **Sambungkan Robot**.
3. Pilih `SAUVAC-TERU01`, masukkan PIN **0000**.
4. Buka halaman Parameter dan Misi — data tampil sesudah dibaca dari robot.

### Build dari source

```bash
pio run
pio run --target upload
```

---

## Misi Bawaan

Jalur bawaan mengikuti syarat video pra-kualifikasi SAUVC 2027:
berenang tanpa tether minimal 20 detik — menyelam, berenang lurus,
berputar 180° searah jarum jam, lalu berenang kembali.

| Langkah | Aksi | Daya | Durasi | Target |
|---|---|---|---|---|
| 1 | Menyelam | 35% | 5 dtk | 80 cm |
| 2 | Maju lurus | 30% | 8 dtk | 80 cm |
| 3 | Putar 180° | 30% | 6 dtk | 80 cm |
| 4 | Maju kembali | 30% | 8 dtk | 80 cm |
| 5 | Melayang | 0% | 10 dtk | 80 cm |
| 6 | Naik | 35% | 5 dtk | Permukaan |

---

## Keselamatan

- Lepas baling-baling atau tahan robot kuat-kuat saat tes motor di darat.
- Baling-baling thruster wajib berpelindung (shroud).
- Kill switch fisik berwarna cerah, mudah dijangkau penyelam di dalam air.
- Robot tidak boleh bocor atau mencemari kolam.
- Ukuran maksimum 140 × 100 × 100 cm, berat maksimum 52 kg di udara.

---

<p align="center">
  <img src="https://capsule-render.vercel.app/api?type=waving&color=C2410C&height=110&section=footer&text=TERU%20UBB%20%C2%B7%20SAUVAC%202027&fontSize=26&fontColor=FAF9F6" alt="Footer TERU UBB" width="100%">
</p>

<p align="center"><sub>Dibangun oleh tim TERU, Universitas Bangka Belitung — Teknik Elektro.</sub></p>
