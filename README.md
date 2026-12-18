# SAUVAC 2027 TERU UBB

Firmware AUV 6 thruster untuk Raspberry Pi Pico W. Badan robot tertutup,
semua setting lewat aplikasi HP dengan Bluetooth LE. Wi-Fi, simulator,
HIL, injeksi sensor, dan CLI perintah bebas sudah dihapus.

## Cara pakai

1. Hidupkan robot. Robot masuk mode servis dan mengiklankan Bluetooth
   dengan nama `SAUVAC-TERU01` (nama bisa diubah di parameter).
2. Sambungkan aplikasi HP. PIN pairing bawaan **0000**. ESC berbunyi
   satu kali saat pairing berhasil bila ESC mendukung bunyi inisialisasi.
3. Atur parameter dan misi dari aplikasi. Nilai yang tampil di aplikasi
   adalah nilai yang dibaca balik dari robot.
4. Tes motor dari halaman Tes: per thruster T1-T6, Tes Semua Motor, dan
   tes arah gerakan. Daya dan durasi tes dibatasi parameter Mode Tes,
   maksimum 2 detik. Lepas tombol atau koneksi putus, thruster netral.
5. Letakkan robot mengapung, jalankan autorun dari aplikasi atau aktifkan
   parameter Autorun. Selama hitung mundur thruster netral. Di akhir
   jeda robot melakukan tare kedalaman, level IMU, dan bias gyro hanya
   bila bacaan stabil. Bila robot diangkat, miring ekstrem, atau bacaan
   tidak stabil, autorun batal dan ESC berbunyi pola gagal.
6. Saat misi berjalan Bluetooth mati dan robot otonom mengikuti
   `jalur.json`. Data direkam ke log kotak hitam di LittleFS.
7. Sesudah robot naik ke permukaan Bluetooth menyala lagi. Unduh laporan
   dari aplikasi untuk melihat grafik kedalaman, roll, pitch, laju yaw,
   dan kejadian per langkah misi.

Bluetooth tidak menembus air. Tuning hanya bisa saat robot di darat atau
mengapung dengan antena di atas air. Perubahan saat menyelam dilakukan
lewat penimpaan parameter per langkah misi.

## Parameter

Aplikasi membangun halaman parameter dari daftar resmi firmware
(`param.list`), jadi parameter baru otomatis tampil di HP. Kelompoknya:
Keselamatan, PID Kedalaman, PID Roll, PID Pitch (hanya-baca sampai
otoritas thruster terverifikasi fisik), Gerak, Thruster T1-T6, ESC,
Trim Pasangan, Kalibrasi, Autorun, Sensor, Mode Tes, dan Pairing.

Kelas ubah tiap parameter: `live` boleh saat mengapung, `idle_only`
hanya saat disarmed, `reboot` berlaku setelah restart, `readonly`
diubah lewat tombol kalibrasi. Perubahan masuk pending dulu, lalu
Terapkan, Simpan, atau Batalkan.

Parameter penting tim ini: redaman putar dari gyro Z (bukan penahan arah,
robot belum punya kompas), bias daya apung, batas kedalaman dan
kemiringan abort, kedalaman kolam lokasi, tau filter sikap dan tekanan,
serta varian MS5803 yang wajib dicocokkan dengan modul fisik.

## Misi

Misi tersimpan sebagai `jalur.json` di LittleFS, maksimum 32 langkah.
Tiap langkah: nama, aksi, daya, durasi, target kedalaman, mask motor,
dan penimpaan parameter live per langkah pada kunci `params`
(`pid_depth_kp`, `pid_depth_ki`, `pid_depth_kd`, `buoyancy_bias`,
`yaw_damp_kp`). Langkah bertarget kedalaman wajib menyertakan thruster
vertikal T5 dan T6. Total durasi misi dibatasi parameter keselamatan.

Contoh langkah:

```json
{"langkah":2,"nama":"Maju lurus","aksi":"maju","daya":20,
 "durasi_detik":12,"target_cm":50,"motor_mask":63,
 "params":{"pid_depth_kp":0.8,"buoyancy_bias":3}}
```

## Protokol Bluetooth

- Service `7c9e0001-5a4f-4c55-9a75-766163323037`
- Telemetri `7c9e0002-...` notify, Perintah `7c9e0003-...` write,
  Respons `7c9e0004-...` notify, Berkas `7c9e0005-...` write + notify
- Pesan JSON ringkas dengan `id` permintaan dan respons yang sama.
- Pesan panjang dipecah dengan bingkai: byte 0 nomor urut potongan,
  byte 1 bernilai 1 pada potongan terakhir.
- Operasi daftar putih saja: `hello`, `status.get`, `param.list`,
  `param.get`, `param.set`, `param.apply`, `param.save`,
  `param.discard`, `param.defaults`, `mission.get`, `mission.put`,
  `calib.depth`, `calib.level`, `calib.gyro`, `test.motor`,
  `test.direction`, `test.stop`, `autorun.arm`, `stop`, `log.list`,
  `log.get`, `log.delete`. Ganti firmware lewat Bluetooth adalah tahap
  akhir dan saat ini dijawab jujur belum diimplementasikan.

## Keselamatan

- Tidak ada perintah bebas lewat Bluetooth, tidak ada raw ESC max/min.
- Misi dan PID hanya memakai sensor asli MPU-6050 dan MS5803.
- Hardware watchdog RP2040 1 detik dan timeout I2C 25 ms.
- Trim thruster diterapkan sebelum jepitan akhir limit daya.
- Mixer dinormalisasi saat saturasi dan diberi ramp.
- Abort otomatis: sensor tidak segar, kedalaman atau kemiringan melewati
  batas, total misi terlalu lama. Aksi abort bisa diatur naik ke
  permukaan atau berhenti total.
- Mode Tes hanya mode servis disarmed, daya dibatasi, maksimum 2 detik,
  koneksi putus berarti thruster netral.

## Build

```bash
pio run -e picow
```

Flash awal dan recovery darurat lewat USB di meja. Operasi normal tidak
membutuhkan USB dan tidak membuka badan robot.

## Belum terverifikasi hardware

Build lokal bukan bukti robot bekerja. Yang wajib diuji di meja dan
kolam sebelum lomba: pairing PIN dan bonding di HP anggota, bunyi ESC
dari pulsa netral tanpa memutar thruster, jarak Bluetooth dengan hull
tertutup, Bluetooth tidak mengganggu loop kontrol 50 Hz, varian MS5803
yang terpasang, sensor tekanan benar-benar merasakan air luar, jalur
pembacaan tegangan baterai, dan arah tiap gerakan di air dangkal.
