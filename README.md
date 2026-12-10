# Sein Motor Otomatis — ESP32 + MPU6050 + 2 LED Sein

Lampu sein motor sering lupa dimatikan setelah belok — pengendara di
belakang jadi bingung dan bisa membunyikan klakson. Alat kecil ini
mematikan sein sendiri begitu belok selesai, dan berbunyi dua kali
sebagai tandanya.

Tekan tombol sein kiri atau kanan, lampu sein sisi itu berkedip seperti
sein motor biasa. Modul MPU6050 merasakan putaran motor saat belok;
begitu motor lurus lagi, sein mati sendiri. Kalau 12 detik tidak ada
belok yang terdeteksi (misalnya tombol tertekan tidak sengaja), sein
tetap mati sendiri sebagai pengaman.

Video penjelasan (60 detik):
https://www.youtube.com/shorts/aagfCAbnmRA

## Komponen

| Bagian | Keterangan |
|---|---|
| ESP32 DevKit | Otak alat |
| MPU6050 | Sensor gerak 6-axis (giroskop + akselerometer), alamat I2C 0x68 |
| LED kuning x2 | Lampu sein kiri dan kanan, masing-masing seri resistor 220 ohm |
| Buzzer aktif | Bunyi tanda sein mati otomatis (aktif HIGH) |
| Tombol x2 | Tombol sein kiri dan kanan (INPUT_PULLUP) |

## Wiring

| Dari | Ke |
|---|---|
| MPU6050 SDA | ESP32 GPIO21 |
| MPU6050 SCL | ESP32 GPIO22 |
| MPU6050 VCC | ESP32 3V3 |
| LED sein kiri (anoda) | ESP32 GPIO25 (katoda ke GND lewat resistor 220 ohm) |
| LED sein kanan (anoda) | ESP32 GPIO26 (katoda ke GND lewat resistor 220 ohm) |
| Buzzer + | ESP32 GPIO27 (aktif HIGH) |
| Tombol sein kiri | ESP32 GPIO32 → GND (tekan = LOW) |
| Tombol sein kanan | ESP32 GPIO33 → GND (tekan = LOW) |
| Semua GND | Digabung |
| Daya | Kabel USB 5V ke port USB ESP32 |

Skema lengkap: [schematic.png](schematic.png)

## Cara kerja

1. Tekan tombol sein kiri atau kanan — LED sein sisi itu berkedip
   (nyala 330 ms, mati 330 ms, sekitar 90 kedipan per menit).
2. ESP32 membaca kecepatan putar sumbu Z dari giroskop MPU6050 tiap
   50 ms, langsung lewat I2C mentah tanpa library tambahan.
3. Begitu putaran naik di atas 25 derajat per detik, alat tahu belok
   sedang berlangsung.
4. Begitu putaran turun di bawah 10 derajat per detik selama 600 ms,
   belok dianggap selesai — sein mati sendiri, buzzer berbunyi dua kali.
5. Pengaman: kalau 12 detik setelah sein dinyalakan tidak ada belok,
   sein tetap mati sendiri dan buzzer berbunyi sekali.
6. Tekan tombol sisi yang sama sekali lagi untuk mematikan sein secara
   manual; tekan tombol sisi berlawanan untuk pindah sisi.

## Konfigurasi

Semua angka yang bisa diubah ada di bagian atas sketch
(`SeinMotorOtomatisMpu6050.ino`):

- `AMBANG_BELOK_MULAI_DPS` = 25 derajat/detik — putaran di atas ini
  dianggap belok mulai (belok motor biasa 30–60 derajat/detik).
- `AMBANG_BELOK_SELESAI_DPS` = 10 derajat/detik — putaran di bawah ini
  dianggap motor sudah lurus lagi.
- `WAKTU_BELOK_SELESAI_MS` = 600 ms — putaran harus mereda selama ini
  baru sein dimatikan (supaya goyangan sesaat tidak mematikan sein).
- `BATAS_TANPA_BELOK_MS` = 12000 ms — pengaman lupa matikan.
- `USE_BUZZER` = true — ubah ke false bila tidak memakai buzzer.

## Angka compile (terverifikasi)

- Sketch: 316.301 byte flash (24% dari 1.310.720 byte)
- RAM: 24.632 byte (7% dari 327.680 byte)
- Board: ESP32 DevKit, arduino-cli 1.6.0, ESP32 core 4.0.0
- Library tambahan: tidak ada (MPU6050 dibaca langsung lewat Wire.h,
  register WHO_AM_I diperiksa saat start)

## Cara compile

```bash
arduino-cli compile --fqbn esp32:esp32:esp32 SeinMotorOtomatisMpu6050
```
