# Source Code (`code/`)

Sistem Klasifikasi Warna Benda Berbasis AI (KNN) Menggunakan ESP32-S3 dan FreeRTOS.

## Program Utama
- Folder sketch: `code/klasifikasi_warna_knn/`
  - `klasifikasi_warna_knn.ino` — program utama lengkap dalam **1 file tunggal** (9 kelas warna + dataset bawaan + normalisasi + KNN + 5 task FreeRTOS + komunikasi `Queue` & `Mutex` + PWM LED RGB + menu kalibrasi Serial + pengukuran deadline otomatis).

## Konfigurasi Perangkat Keras & Pin (ESP32-S3)
| Komponen | Pin ESP32-S3 | Keterangan |
|---|---|---|
| TCS34725 VCC | `3V3` | Catu daya 3,3 V |
| TCS34725 GND | `GND` | Ground bersama |
| TCS34725 SDA | `GPIO 8` | Data I²C |
| TCS34725 SCL | `GPIO 9` | Clock I²C (400 kHz) |
| LED RGB R | `GPIO 4` | Resistor 220 Ω (Common Cathode) |
| LED RGB G | `GPIO 5` | Resistor 220 Ω (Common Cathode) |
| LED RGB B | `GPIO 6` | Resistor 220 Ω (Common Cathode) |
| LED Common | `GND` | Kaki katode bersama |

## Papan, Core, dan Pustaka (Library)
- **Board:** ESP32-S3 (mis. `ESP32S3 Dev Module` atau `XIAO_ESP32S3`)
- **Arduino Core:** `esp32` by Espressif Systems (mendukung Core 2.x maupun 3.x)
- **Library yang perlu diinstal di Arduino IDE:**
  1. `Adafruit TCS34725` (beserta dependensinya `Adafruit BusIO`)
  2. `Wire` & `Preferences` (sudah bawaan ESP32 Arduino Core)

## Cara Mengunggah
1. Buka `code/klasifikasi_warna_knn/klasifikasi_warna_knn.ino` di Arduino IDE.
2. Pilih Board **ESP32-S3** dan aktifkan **USB CDC On Boot: Enabled** (jika memakai port USB native ESP32-S3 agar Serial Monitor muncul).
3. Install library `Adafruit TCS34725` lewat Library Manager, lalu klik **Upload**.
4. Buka Serial Monitor pada baud rate **115200**.

## Cara Kalibrasi 9 Warna & Mengulang Pengukuran Waktu
1. Ketik `help` di Serial Monitor untuk melihat daftar ID warna (`0`–`8`).
2. Jika ingin kalibrasi dari nol agar akurat dengan pencahayaan tempat pengujian:
   - Ketik `clear` untuk mengosongkan dataset.
   - Letakkan benda warna ke-`id` di depan sensor, lalu ketik `cal 0` (Merah), `cal 1` (Hijau), ..., `cal 8` (Hitam). Data otomatis tersimpan di Flash NVS ESP32-S3.
   - Ketik `dump` untuk menyalin dataset terkalibrasi ke `dataset.h` atau tabel laporan.
3. **Pengukuran waktu & deadline (minimal 30 detik):**
   - Ketik `resetstats`, biarkan alat berjalan ≥ 30 detik (tiap 30 detik program juga mencetak laporan otomatis), atau ketik `stats` untuk melihat nilai **Min / Avg / Max (µs)**, **Miss**, dan **Stack High Water Mark** tiap task.
