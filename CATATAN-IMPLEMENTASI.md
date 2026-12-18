# Catatan Implementasi SAUVAC Bluetooth

Mulai: 18 Desember 2026. Salinan lokal dari commit `4e7ffe7`.
Izin user: implementasi + build lokal. Dilarang flash, dilarang push.

## Kemajuan
- [x] Salinan kerja dibuat, `simulasi_auv/` dihapus.
- [x] Config v9 + parameter baru + migrasi v8 terverifikasi checksum.
- [x] Sensor: injeksi dihapus, timestamp per sensor, bias gyro, filter tau, timeout I2C.
- [x] Misi: parameter per langkah, validasi mask vertikal + total durasi.
- [x] Bluetooth LE + registry parameter + operasi daftar putih.
- [x] Mode Tes, autorun 8C, tare stabil 8B, log kotak hitam.
- [x] Hapus cli/wireless_config, README Bahasa Indonesia.
- [x] Build PlatformIO BERHASIL 18 Des 2026: RAM 38,7% (101.340/262.144 byte), Flash 51,8% (541.116/1.044.480 byte), firmware.uf2 1,1 MB di .pio/build/picow/. Belum flash, belum uji hardware.

## Keputusan tahap ini
- Ganti firmware lewat Bluetooth dijawab `not_implemented` (tahap akhir).
- Radio saat misi: advertising berhenti + koneksi diputus; chip CYW43 belum dimatikan total.
- Tegangan baterai dilaporkan belum diketahui sampai jalur ukur VSYS terverifikasi.
- Aplikasi Android lama (UDP/Wi-Fi) belum diganti; prompt aplikasi terpisah sudah dibuat.
- Varian MS5803 jadi parameter, rumus tetap basis 01BA sampai modul fisik dikonfirmasi.
