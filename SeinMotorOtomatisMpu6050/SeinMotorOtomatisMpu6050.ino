// Sein Motor Otomatis — ESP32 + MPU6050 + 2 LED Sein + Buzzer + 2 Tombol
//
// Masalah yang diselesaikan: lampu sein motor sering lupa dimatikan
// setelah belok — pengendara di belakang bingung dan bisa membunyikan
// klakson. Alat ini mematikan sein sendiri begitu belok selesai.
//
// Cara kerja:
//   1. Tekan tombol sein kiri/kanan -> LED sein sisi itu berkedip
//      (seperti sein motor biasa, sekitar 90 kedipan per menit).
//   2. Modul MPU6050 membaca kecepatan putar (giroskop sumbu Z) tiap
//      50 ms. Saat motor mulai belok, putaran naik di atas ambang
//      25 derajat per detik -> alat tahu belok sedang berlangsung.
//   3. Begitu belok selesai (putaran turun di bawah 10 derajat per
//      detik selama 600 ms), sein mati sendiri dan buzzer berbunyi
//      dua kali sebagai tanda.
//   4. Pengaman: kalau 12 detik setelah sein dinyalakan tidak ada
//      belok yang terdeteksi (misalnya tombol tertekan tidak sengaja),
//      sein tetap mati sendiri dan buzzer berbunyi sekali.
//   5. Tekan tombol sisi yang sama sekali lagi -> sein mati manual.
//      Tekan tombol sisi berlawanan -> sein pindah sisi.
//
// Angka datasheet MPU6050 (InvenSense, terverifikasi 26 Nov 2026):
//   Sensor            : akselerometer 3 sumbu + giroskop 3 sumbu (6-axis IMU)
//   Alamat I2C        : 0x68 (pin AD0 ke GND)
//   Giroskop          : rentang default +-250 derajat/detik,
//                       131 LSB per derajat/detik (16-bit ADC)
//   Register baca     : 0x47 (GYRO_ZOUT_H) dan 0x48, 2 byte sekaligus
//   PWR_MGMT_1 (0x6B) : tulis 0 untuk membangunkan chip dari sleep
//   WHO_AM_I (0x75)   : harus terbaca 0x68 bila modul tersambung benar
//
// Wiring:
//   MPU6050 VCC -> ESP32 3V3
//   MPU6050 GND -> ESP32 GND
//   MPU6050 SDA -> ESP32 GPIO21 (SDA I2C)
//   MPU6050 SCL -> ESP32 GPIO22 (SCL I2C)
//   LED sein kiri  -> ESP32 GPIO25 (seri resistor 220 ohm ke GND)
//   LED sein kanan -> ESP32 GPIO26 (seri resistor 220 ohm ke GND)
//   Buzzer + -> ESP32 GPIO27 (aktif HIGH)
//   Buzzer - -> ESP32 GND
//   Tombol sein kiri  -> ESP32 GPIO32 (INPUT_PULLUP, tekan = ke GND)
//   Tombol sein kanan -> ESP32 GPIO33 (INPUT_PULLUP, tekan = ke GND)
//   Daya: kabel USB 5 V ke port USB ESP32
//
// Library yang dibutuhkan (Arduino IDE / arduino-cli):
//   (MPU6050 TIDAK butuh library eksternal — dibaca langsung lewat Wire.h)
//
// Compile:
//   arduino-cli compile --fqbn esp32:esp32:esp32 SeinMotorOtomatisMpu6050
//
// Skema + repo: https://github.com/oerban70-cloud/sein-motor-otomatis-mpu6050

#include <Wire.h>
#include <math.h>

// ---------------------------------------------------------------------------
// Konfigurasi — semua angka yang bisa diubah ada di sini, bukan di tengah kode
// ---------------------------------------------------------------------------

// Nyalakan buzzer tanda sein mati atau tidak (false = tanpa buzzer)
#define USE_BUZZER true

// Pin bus I2C (pin default ESP32 DevKit)
const uint8_t PIN_I2C_SDA = 21;
const uint8_t PIN_I2C_SCL = 22;

// Pin LED sein (anoda LED, katoda ke GND lewat resistor 220 ohm)
const uint8_t PIN_SEIN_KIRI  = 25;
const uint8_t PIN_SEIN_KANAN = 26;

// Pin buzzer aktif (HIGH = bunyi)
const uint8_t PIN_BUZZER = 27;

// Pin tombol sein (INPUT_PULLUP: tekan = LOW ke GND)
const uint8_t PIN_TOMBOL_KIRI  = 32;
const uint8_t PIN_TOMBOL_KANAN = 33;

// Alamat I2C MPU6050
const uint8_t ADDR_MPU6050 = 0x68;  // pin AD0 modul ke GND

// --- Register MPU6050 (datasheet) ---
const uint8_t REG_PWR_MGMT_1  = 0x6B;  // tulis 0 = bangun dari sleep
const uint8_t REG_WHO_AM_I    = 0x75;  // harus terbaca 0x68
const uint8_t NILAI_WHO_AM_I  = 0x68;  // nilai yang diharapkan
const uint8_t REG_GYRO_ZOUT_H = 0x47;  // awal blok baca 2 byte giroskop Z

// --- Skala giroskop (datasheet, rentang default +-250 derajat/detik) ---
// Giroskop +-250 derajat/detik: 131 LSB per derajat/detik.
const float LSB_PER_DPS_MPU6050 = 131.0;

// --- Deteksi belok dari kecepatan putar sumbu Z ---
// Belok motor biasa: putaran 30-60 derajat per detik. Ambang mulai belok
// 25 derajat/detik: cukup tinggi supaya goyangan setang di jalan lurus
// tidak terhitung belok, cukup rendah supaya belok pelan tetap ketahuan.
const float AMBANG_BELOK_MULAI_DPS = 25.0;
// Ambang belok selesai 10 derajat/detik: putaran sudah nyaris lurus lagi.
const float AMBANG_BELOK_SELESAI_DPS = 10.0;
// Putaran harus di bawah ambang selesai selama ini baru dianggap belok
// selesai (milidetik) — supaya goyangan sesaat tidak mematikan sein.
const unsigned long WAKTU_BELOK_SELESAI_MS = 600;

// --- Pengaman lupa matikan ---
// Kalau sekian lama tidak ada belok terdeteksi setelah sein dinyalakan,
// sein tetap mati sendiri (milidetik).
const unsigned long BATAS_TANPA_BELOK_MS = 12000;

// --- Kedipan sein ---
// Sein motor standar sekitar 90 kedipan per menit: nyala 330 ms,
// mati 330 ms.
const unsigned long WAKTU_SEIN_NYALA_MS = 330;
const unsigned long WAKTU_SEIN_MATI_MS  = 330;

// Seberapa sering giroskop dibaca (milidetik)
const unsigned long INTERVAL_BACA_MS = 50;

// Debounce tombol sein (milidetik)
const unsigned long DEBOUNCE_TOMBOL_MS = 50;

// Durasi bunyi buzzer tiap peringatan (milidetik)
const unsigned long DURASI_BUNYI_MS = 150;
const uint8_t JUMLAH_BUNYI_MATI_OTOMATIS = 2;
const uint8_t JUMLAH_BUNYI_PENGAMAN = 1;

// ---------------------------------------------------------------------------
// Status sein
// ---------------------------------------------------------------------------

// Sisi sein yang sedang aktif: 0 = mati, 1 = kiri, 2 = kanan
const uint8_t SEIN_MATI  = 0;
const uint8_t SEIN_KIRI  = 1;
const uint8_t SEIN_KANAN = 2;
uint8_t seinAktif = SEIN_MATI;

// Tahap deteksi belok: 0 = menunggu belok, 1 = sedang belok
const uint8_t TUNGGU_BELOK = 0;
const uint8_t SEDANG_BELOK = 1;
uint8_t tahapBelok = TUNGGU_BELOK;

// Waktu sein dinyalakan dan waktu putaran terakhir di bawah ambang selesai
unsigned long waktuSeinNyalaMs = 0;
unsigned long waktuPutaranRendahMs = 0;

// Status kedipan sein
bool seinSedangMenyala = false;
unsigned long waktuKedipBerubahMs = 0;

// Status tombol (debounce)
bool tombolKiriTerakhirDitekan = false;
bool tombolKananTerakhirDitekan = false;
bool tombolKiriSudahDitangani = false;
bool tombolKananSudahDitangani = false;
unsigned long waktuTombolKiriBerubahMs = 0;
unsigned long waktuTombolKananBerubahMs = 0;

// ---------------------------------------------------------------------------
// Tulis satu byte ke register MPU6050
// ---------------------------------------------------------------------------
void tulisRegisterMpu6050(uint8_t alamatRegister, uint8_t nilai) {
  Wire.beginTransmission(ADDR_MPU6050);
  Wire.write(alamatRegister);
  Wire.write(nilai);
  Wire.endTransmission();
}

// ---------------------------------------------------------------------------
// Baca satu byte dari register MPU6050.
// Mengembalikan -1 bila MPU6050 tidak menjawab.
// ---------------------------------------------------------------------------
int bacaRegisterMpu6050(uint8_t alamatRegister) {
  Wire.beginTransmission(ADDR_MPU6050);
  Wire.write(alamatRegister);
  if (Wire.endTransmission(false) != 0) {
    return -1;  // MPU6050 tidak menjawab
  }
  Wire.requestFrom(ADDR_MPU6050, (uint8_t)1);
  if (Wire.available() < 1) {
    return -1;  // data tidak datang
  }
  return Wire.read();
}

// ---------------------------------------------------------------------------
// Baca kecepatan putar sumbu Z dari MPU6050 (2 byte dari register 0x47).
// Hasil dalam derajat per detik (positif = belok kiri, negatif = kanan).
// Mengembalikan false bila MPU6050 tidak menjawab.
// ---------------------------------------------------------------------------
bool bacaPutaranZ(float &putaranZ) {
  Wire.beginTransmission(ADDR_MPU6050);
  Wire.write(REG_GYRO_ZOUT_H);
  if (Wire.endTransmission(false) != 0) {
    return false;  // MPU6050 tidak menjawab
  }
  Wire.requestFrom(ADDR_MPU6050, (uint8_t)2);
  if (Wire.available() < 2) {
    return false;  // data tidak lengkap
  }
  int16_t mentahZ = (Wire.read() << 8) | Wire.read();
  putaranZ = mentahZ / LSB_PER_DPS_MPU6050;
  return true;
}

// ---------------------------------------------------------------------------
// Nyalakan sein di satu sisi (mematikan sisi lain bila sedang menyala).
// ---------------------------------------------------------------------------
void nyalakanSein(uint8_t sisi, unsigned long sekarangMs) {
  seinAktif = sisi;
  tahapBelok = TUNGGU_BELOK;
  waktuSeinNyalaMs = sekarangMs;
  waktuPutaranRendahMs = sekarangMs;
  seinSedangMenyala = true;
  waktuKedipBerubahMs = sekarangMs;
  digitalWrite(PIN_SEIN_KIRI, (sisi == SEIN_KIRI) ? HIGH : LOW);
  digitalWrite(PIN_SEIN_KANAN, (sisi == SEIN_KANAN) ? HIGH : LOW);
  Serial.print("Sein ");
  Serial.print(sisi == SEIN_KIRI ? "kiri" : "kanan");
  Serial.println(" dinyalakan.");
}

// ---------------------------------------------------------------------------
// Matikan sein (kedua LED padam). Alasan dicatat di Serial.
// ---------------------------------------------------------------------------
void matikanSein(const char *alasan) {
  seinAktif = SEIN_MATI;
  tahapBelok = TUNGGU_BELOK;
  seinSedangMenyala = false;
  digitalWrite(PIN_SEIN_KIRI, LOW);
  digitalWrite(PIN_SEIN_KANAN, LOW);
  Serial.print("Sein mati sendiri: ");
  Serial.println(alasan);
}

// ---------------------------------------------------------------------------
// Bunyikan buzzer beberapa kali (tanda sein mati otomatis).
// ---------------------------------------------------------------------------
void bunyikanBuzzer(uint8_t jumlahBunyi) {
  if (!USE_BUZZER) {
    return;
  }
  for (uint8_t i = 0; i < jumlahBunyi; i++) {
    digitalWrite(PIN_BUZZER, HIGH);
    delay(DURASI_BUNYI_MS);
    digitalWrite(PIN_BUZZER, LOW);
    delay(DURASI_BUNYI_MS);
  }
}

// ---------------------------------------------------------------------------
// Kedipan sein: nyala 330 ms, mati 330 ms, berulang selama sein aktif.
// ---------------------------------------------------------------------------
void perbaruiKedipanSein(unsigned long sekarangMs) {
  if (seinAktif == SEIN_MATI) {
    return;
  }
  uint8_t pinAktif = (seinAktif == SEIN_KIRI) ? PIN_SEIN_KIRI : PIN_SEIN_KANAN;
  unsigned long lamaFaseMs = seinSedangMenyala ? WAKTU_SEIN_NYALA_MS
                                               : WAKTU_SEIN_MATI_MS;
  if (sekarangMs - waktuKedipBerubahMs >= lamaFaseMs) {
    seinSedangMenyala = !seinSedangMenyala;
    waktuKedipBerubahMs = sekarangMs;
    digitalWrite(pinAktif, seinSedangMenyala ? HIGH : LOW);
  }
}

// ---------------------------------------------------------------------------
// Cek tombol sein (debounce 50 ms, satu tekanan = satu aksi).
// Tekan sisi yang sama = matikan manual, tekan sisi berlawanan =
// pindah sisi. Mengembalikan true bila ada tombol yang ditekan.
// ---------------------------------------------------------------------------
bool cekTombolSein(unsigned long sekarangMs) {
  bool ditekan = false;

  bool kiriDitekan = (digitalRead(PIN_TOMBOL_KIRI) == LOW);
  if (kiriDitekan != tombolKiriTerakhirDitekan) {
    tombolKiriTerakhirDitekan = kiriDitekan;
    waktuTombolKiriBerubahMs = sekarangMs;
  }
  if (kiriDitekan &&
      (sekarangMs - waktuTombolKiriBerubahMs) >= DEBOUNCE_TOMBOL_MS &&
      !tombolKiriSudahDitangani) {
    if (seinAktif == SEIN_KIRI) {
      matikanSein("dimatikan manual");
    } else {
      nyalakanSein(SEIN_KIRI, sekarangMs);
    }
    tombolKiriSudahDitangani = true;  // satu tekanan = satu aksi
    ditekan = true;
  }
  if (!kiriDitekan) {
    tombolKiriSudahDitangani = false;  // tombol dilepas, siap ditekan lagi
  }

  bool kananDitekan = (digitalRead(PIN_TOMBOL_KANAN) == LOW);
  if (kananDitekan != tombolKananTerakhirDitekan) {
    tombolKananTerakhirDitekan = kananDitekan;
    waktuTombolKananBerubahMs = sekarangMs;
  }
  if (kananDitekan &&
      (sekarangMs - waktuTombolKananBerubahMs) >= DEBOUNCE_TOMBOL_MS &&
      !tombolKananSudahDitangani) {
    if (seinAktif == SEIN_KANAN) {
      matikanSein("dimatikan manual");
    } else {
      nyalakanSein(SEIN_KANAN, sekarangMs);
    }
    tombolKananSudahDitangani = true;  // satu tekanan = satu aksi
    ditekan = true;
  }
  if (!kananDitekan) {
    tombolKananSudahDitangani = false;  // tombol dilepas, siap ditekan lagi
  }

  return ditekan;
}

// ---------------------------------------------------------------------------
// Deteksi belok dari kecepatan putar. Dipanggil tiap 50 ms saat sein aktif.
// ---------------------------------------------------------------------------
void deteksiBelok(float putaranZ, unsigned long sekarangMs) {
  float besarPutaran = fabs(putaranZ);

  if (tahapBelok == TUNGGU_BELOK) {
    // Putaran naik di atas ambang = belok mulai.
    if (besarPutaran > AMBANG_BELOK_MULAI_DPS) {
      tahapBelok = SEDANG_BELOK;
      Serial.print("Belok terdeteksi, putaran ");
      Serial.print(putaranZ, 1);
      Serial.println(" derajat/detik.");
    }
    // Pengaman: terlalu lama tidak ada belok -> matikan sendiri.
    if (sekarangMs - waktuSeinNyalaMs >= BATAS_TANPA_BELOK_MS) {
      matikanSein("tidak ada belok dalam 12 detik");
      bunyikanBuzzer(JUMLAH_BUNYI_PENGAMAN);
    }
    return;
  }

  // Sedang belok: pantau kapan putaran mereda.
  if (besarPutaran < AMBANG_BELOK_SELESAI_DPS) {
    if (sekarangMs - waktuPutaranRendahMs >= WAKTU_BELOK_SELESAI_MS) {
      matikanSein("belok selesai");
      bunyikanBuzzer(JUMLAH_BUNYI_MATI_OTOMATIS);
    }
  } else {
    waktuPutaranRendahMs = sekarangMs;  // putaran masih tinggi, hitung ulang
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_SEIN_KIRI, OUTPUT);
  pinMode(PIN_SEIN_KANAN, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_SEIN_KIRI, LOW);
  digitalWrite(PIN_SEIN_KANAN, LOW);
  digitalWrite(PIN_BUZZER, LOW);
  pinMode(PIN_TOMBOL_KIRI, INPUT_PULLUP);
  pinMode(PIN_TOMBOL_KANAN, INPUT_PULLUP);

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);

  // Bangunkan MPU6050 dari sleep (register PWR_MGMT_1 = 0).
  tulisRegisterMpu6050(REG_PWR_MGMT_1, 0);
  delay(100);

  // Periksa identitas chip (WHO_AM_I harus 0x68).
  int siapa = bacaRegisterMpu6050(REG_WHO_AM_I);
  if (siapa != NILAI_WHO_AM_I) {
    Serial.println("MPU6050 tidak terdeteksi di alamat 0x68.");
    while (true) {
      delay(1000);  // MPU6050 tidak ada: tidak ada gunanya lanjut
    }
  }

  Serial.println("Sein motor otomatis siap. Tekan tombol sein kiri/kanan!");
}

void loop() {
  unsigned long sekarangMs = millis();

  cekTombolSein(sekarangMs);
  perbaruiKedipanSein(sekarangMs);

  if (seinAktif == SEIN_MATI) {
    return;  // sein mati: tidak perlu baca giroskop
  }

  static unsigned long waktuBacaTerakhirMs = 0;
  if (sekarangMs - waktuBacaTerakhirMs < INTERVAL_BACA_MS) {
    return;  // belum waktunya baca lagi
  }
  waktuBacaTerakhirMs = sekarangMs;

  float putaranZ;
  if (!bacaPutaranZ(putaranZ)) {
    Serial.println("MPU6050 tidak menjawab, sein dimatikan demi keamanan.");
    matikanSein("sensor tidak menjawab");
    return;
  }

  deteksiBelok(putaranZ, sekarangMs);
}
