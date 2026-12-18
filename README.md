<p align="center">
  <img src="assets/header.svg" alt="SAUVAC 2027 TERU UBB" width="100%">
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
