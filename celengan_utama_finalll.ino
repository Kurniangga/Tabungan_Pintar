/*
 * =====================================================
 *   CELENGAN PINTAR - Smart Piggy Bank
 *   File   : celengan_utama.ino
 *   Versi  : Final v8 (Deteksi Dipercepat - Opsi Konservatif)
 *   Mikrokontroler : ESP32
 *   Sensor          : TCS3200 (Color Sensor)
 *   Display         : LCD I2C 16x2
 *   Buzzer          : Buzzer Pasif
 * =====================================================
 *
 * KONEKSI PIN:
 *   TCS3200 S0  → GPIO 14
 *   TCS3200 S1  → GPIO 27
 *   TCS3200 S2  → GPIO 26
 *   TCS3200 S3  → GPIO 25
 *   TCS3200 OUT → GPIO 33
 *   TCS3200 OE  → GND
 *   LCD SDA     → GPIO 21
 *   LCD SCL     → GPIO 22
 *   Buzzer (+)  → GPIO 23
 *   Tombol Reset→ GPIO 4  (kaki satu ke GPIO4, kaki lain ke GND)
 *
 * LIBRARY: LiquidCrystal_I2C (Frank de Brabander)
 *
 * =====================================================
 *  CATATAN PENTING
 * =====================================================
 *  Mode kalibrasi SUDAH DIPINDAH ke sketch terpisah:
 *  "kalibrasi_rgb.ino". Kalau mau kalibrasi ulang / tambah
 *  titik sample:
 *    1. Upload "kalibrasi_rgb.ino" ke ESP32 (sketch INI
 *       akan tergantikan sementara, tidak apa-apa).
 *    2. Ikuti instruksi di file itu untuk ambil data warna.
 *    3. Copy baris hasil kalibrasi (dicetak di Serial
 *       Monitor) ke array `samples[]` di bawah.
 *    4. Upload BALIK sketch INI (celengan_utama.ino) ke
 *       ESP32 supaya bisa dipakai menabung lagi.
 *
 *  Kode utama ini HANYA untuk operasi normal: mendeteksi
 *  uang masuk, menambah saldo, dan menyimpan ke EEPROM.
 *
 *  RESET SALDO ada 2 cara (keduanya aktif bersamaan):
 *    1. Serial Monitor: kirim 'R'.
 *    2. Tombol fisik: TAHAN tombol di GPIO4 selama ±2 detik
 *       (lihat RESET_HOLD_MS). Sengaja dibuat tahan-lama,
 *       bukan sekali tekan, supaya saldo tidak hilang cuma
 *       gara-gara kesenggol tidak sengaja. LCD akan
 *       menampilkan hitung mundur selama tombol ditahan;
 *       kalau dilepas sebelum waktunya, reset dibatalkan.
 *
 *  OPTIMASI KECEPATAN (v8): waktu deteksi dipangkas dari
 *  ~4.7 detik jadi ~1.5-2 detik dengan 3 perubahan (risiko
 *  minim, tanpa mengorbankan CHANNEL_DELAY_MS/NUM_SAMPLES
 *  yang lebih rawan crosstalk sensor):
 *    1. Channel Clear (anti-halu) sekarang dicek SEKALI per
 *       proses deteksi, bukan diulang tiap kali baca RGB.
 *    2. MULTI_READ diturunkan dari 5 -> 3 kali baca.
 *    3. SAMPLE_INTERVAL_MS diturunkan dari 15 -> 8 ms.
 *  Kalau nanti mau lebih cepat lagi, opsi lanjutan (risiko
 *  lebih tinggi) ada di NUM_SAMPLES & CHANNEL_DELAY_MS -
 *  tes ulang pakai uji_akurasi.ino kalau itu diubah.
 * =====================================================
 */

#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <EEPROM.h>
#include <math.h>

// ─── LCD ──────────────────────────────────────────────
LiquidCrystal_I2C lcd(0x27, 16, 2);  // ganti 0x3F jika LCD tidak muncul

// ─── PIN TCS3200 ──────────────────────────────────────
#define TCS_S0   14
#define TCS_S1   27
#define TCS_S2   26
#define TCS_S3   25
#define TCS_OUT  33

// ─── PIN Buzzer ───────────────────────────────────────
#define BUZZER_PIN 23

// ─── PIN Tombol Reset Fisik ────────────────────────────
// Kabel tombol: satu kaki ke pin ini, kaki satunya ke GND.
// Pakai INPUT_PULLUP internal, jadi tidak perlu resistor
// tambahan. Tombol dianggap DITEKAN saat pin baca LOW.
#define BUTTON_RESET_PIN   4

// Tombol harus DITAHAN selama sekian ms baru reset ke-trigger.
// Ini sengaja dibuat "tahan lama" (bukan sekali tekan langsung
// reset) supaya saldo tidak hilang cuma gara-gara kesenggol/
// keserempet tidak sengaja.
#define RESET_HOLD_MS      2000
// Anti-bouncing tombol mekanik (delay minimum sebelum mulai
// dihitung sebagai "ditahan").
#define DEBOUNCE_MS        70

// ─── EEPROM ───────────────────────────────────────────
#define EEPROM_SIZE 8
#define EEPROM_ADDR 0

// ─── KONFIGURASI SENSOR ───────────────────────────────
#define KERTAS_COOLDOWN_MS  3000
#define CHANNEL_DELAY_MS    80
#define NUM_SAMPLES         9     // harus ganjil (untuk median)
#define SAMPLE_INTERVAL_MS  8     // (turun dari 15) jeda antar pembacaan channel SAMA
#define MULTI_READ          3     // (turun dari 5) baca 3x lalu rata-rata

// Threshold jarak maksimum untuk diterima sebagai "dikenal sama sekali"
// Naikkan jika uang sering "tidak dikenal", turunkan jika sering salah
#define MAX_MATCH_DISTANCE   6.0

// Selisih minimum antara jarak pemenang vs jarak rival (denom lain).
// Kalau selisihnya lebih kecil dari ini -> dianggap AMBIGU (mirip).
// Naikkan nilai ini kalau sistem masih sering ketuker antar pecahan.
// Turunkan kalau sistem jadi terlalu sering menolak (ambigu palsu).
#define AMBIGUITY_MARGIN     2.0

// Bobot per channel (R lebih diberi bobot karena paling membedakan)
#define WEIGHT_R  2.5
#define WEIGHT_G  1.5
#define WEIGHT_B  1.0

// ─── DETEKSI KEBERADAAN OBJEK (Anti sensor "halu") ────
// TCS3200 punya 4 mode filter lewat kombinasi S2/S3:
//   (LOW,LOW)=Red   (HIGH,HIGH)=Green
//   (LOW,HIGH)=Blue (HIGH,LOW)=Clear (tanpa filter warna)
// Channel Clear dipakai sbg GERBANG "ada objek atau tidak"
// sebelum sistem repot-repot mencocokkan warna. Nilai
// mentahnya jauh lebih KECIL (=lebih terang/cepat) saat ada
// uang memantulkan cahaya dari dekat, dibanding saat sensor
// kosong (cuma menangkap cahaya ambient yang jauh lebih
// redup/lambat).
//
// ⚠️ WAJIB DIKALIBRASI SENDIRI! Nilai default di bawah cuma
// tebakan awal. Cara cari nilai yang pas untuk setup kamu:
//   1. Upload sketch ini, buka Serial Monitor (115200 baud).
//   2. DEBUG_CLEAR di bawah defaultnya true, jadi tiap ada
//      pembacaan akan muncul baris "[Clear] raw=...".
//   3. Biarkan sensor KOSONG beberapa detik, catat kira-kira
//      nilai "[Clear] raw=" yang muncul (biasanya cukup besar
//      & stabil).
//   4. Taruh beberapa pecahan uang ASLI berbeda di sensor,
//      catat nilai "[Clear] raw=" yang PALING BESAR di antara
//      semua uang itu.
//   5. Set AMBANG_KOSONG di antara ke-2 nilai itu - agak
//      condong ke nilai uang (misal ~1.2x nilai uang
//      terbesar), supaya:
//        - Semua uang asli tetap LOLOS gerbang ini (tidak
//          ke-anggap kosong)
//        - Sensor kosong tetap DITOLAK di gerbang ini
//          (tidak sampai ke pencocokan warna sama sekali)
//   6. Setelah dapat nilai yang pas & sudah dites beberapa
//      kali, ubah DEBUG_CLEAR jadi false biar Serial Monitor
//      tidak penuh log "[Clear]" terus-menerus.
#define AMBANG_KOSONG   50

const bool DEBUG_CLEAR = false;  // set false setelah selesai kalibrasi AMBANG_KOSONG

// Status hasil deteksi
#define STATUS_EMPTY      -1   // tidak ada objek di sensor
#define STATUS_UNKNOWN    -2   // ada objek, tapi tidak mirip pecahan manapun
#define STATUS_AMBIGUOUS  -3   // ada objek, tapi mirip 2 pecahan berbeda

// ─────────────────────────────────────────────────────
//  DAFTAR PECAHAN UANG
// ─────────────────────────────────────────────────────
struct Denomination {
  const char* name;
  long value;
};

Denomination denominations[] = {
  { "Rp 1.000",   1000   },  // index 0
  { "Rp 2.000",   2000   },  // index 1
  { "Rp 5.000",   5000   },  // index 2
  { "Rp 10.000",  10000  },  // index 3
  { "Rp 20.000",  20000  },  // index 4
  { "Rp 50.000",  50000  },  // index 5
  { "Rp 100.000", 100000 },  // index 6
};
const int NUM_DENOM = sizeof(denominations) / sizeof(denominations[0]);

// ─────────────────────────────────────────────────────
//  SAMPLE KALIBRASI (BANYAK PER PECAHAN)
//
//  Format: { denomIndex, "label", R%, G%, B% }
//  denomIndex mengacu ke index array denominations[] di atas.
//
//  Data di bawah ini hasil kalibrasi. Untuk menambah/ganti,
//  jalankan sketch "kalibrasi_rgb.ino" secara terpisah, lalu
//  tempel baris hasilnya ke sini.
//
//  PENTING: baris dengan R=G=B=0 dianggap "belum diisi" dan
//  otomatis DISKIP saat pencocokan, jadi aman kalau kamu belum
//  sempat kalibrasi semua titik.
// ─────────────────────────────────────────────────────
struct BillSample {
  int   denomIndex;
  const char* label;
  float r_pct, g_pct, b_pct;
};

BillSample samples[] = {
  // ===== Rp 1.000 (index 0) =====
  { 0, "Titik1", 29.17, 33.79, 37.04 },   // noise(std)=0.75
  { 0, "Titik2", 28.53, 34.18, 37.30 },   // noise(std)=0.30
  { 0, "Titik3", 29.24, 34.39, 36.37 },   // noise(std)=0.27
  { 0, "Titik4", 28.35, 33.62, 38.03 },   // noise(std)=1.07
  { 0, "Titik5", 28.63, 34.58, 36.79 },

  // ===== Rp 2.000 (index 1) =====
  { 1, "Titik1", 34.87, 35.45, 29.68 },   // noise(std)=0.11
  { 1, "Titik2", 33.85, 35.77, 30.38 },   // noise(std)=0.09
  { 1, "Titik3", 34.66, 35.63, 29.71 },   // noise(std)=0.14
  { 1, "Titik4", 35.00, 35.72, 29.29 },   // noise(std)=0.20
  { 1, "Titik5", 34.55, 35.68, 29.78 },   // noise(std)=0.13

  // ===== Rp 5.000 (index 2) =====
  { 2, "Titik1", 26.26, 37.54, 36.20 },   // noise(std)=0.79
  { 2, "Titik2", 27.72, 37.18, 35.10 },   // noise(std)=0.37
  { 2, "Titik3", 25.16, 37.13, 37.71 },   // noise(std)=0.32
  { 2, "Titik4", 25.45, 37.31, 37.24 },   // noise(std)=1.31
  { 2, "Titik5", 26.41, 37.52, 36.07 },

  // ===== Rp 10.000 (index 3) =====
  { 3, "Titik1", 35.57, 37.08, 27.35 },   // noise(std)=0.12
  { 3, "Titik2", 35.98, 36.87, 27.14 },   // noise(std)=0.10
  { 3, "Titik3", 34.99, 36.93, 28.08 },   // noise(std)=0.10
  { 3, "Titik4", 34.19, 37.07, 28.74 },   // noise(std)=1.58
  { 3, "Titik5", 36.12, 36.51, 27.38 },

  // ===== Rp 20.000 (index 4) =====
  { 4, "Titik2", 33.88, 33.52, 32.60 },   // noise(std)=0.16
  { 4, "Titik3", 35.05, 32.51, 32.44 },   // noise(std)=0.08
  { 4, "Titik4", 34.52, 33.12, 32.36 },   // noise(std)=0.07
  { 4, "Titik5", 35.04, 32.45, 32.50 },

  // ===== Rp 50.000 (index 5) =====
  { 5, "Titik1", 41.11, 33.50, 25.39 },   // noise(std)=0.42
  { 5, "Titik2", 40.50, 33.66, 25.84 },   // noise(std)=0.25
  { 5, "Titik3", 37.67, 34.28, 28.04 },   // noise(std)=0.30
  { 5, "Titik4", 38.75, 34.12, 27.12 },   // noise(std)=0.20
  { 5, "Titik5", 41.09, 33.41, 25.50 },

  // ===== Rp 100.000 (index 6) =====
  { 6, "Titik1", 26.39, 40.69, 32.93 },   // noise(std)=0.67
  { 6, "Titik2", 24.64, 41.61, 33.75 },   // noise(std)=0.15
  { 6, "Titik3", 29.83, 38.24, 31.93 },   // noise(std)=0.00
  { 6, "Titik4", 28.26, 39.30, 32.44 },   // noise(std)=0.18
  { 6, "Titik5", 26.00, 40.99, 33.01 },
};
const int NUM_SAMPLES_TOTAL = sizeof(samples) / sizeof(samples[0]);

// ─── Struct ───────────────────────────────────────────
struct ColorReading { float r, g, b; };  // simpan sebagai persen

struct DetectResult {
  int   status;            // >=0 -> index denominations[], atau STATUS_*
  int   denomIndex;        // index pecahan pemenang (jika status >= 0 atau AMBIGUOUS)
  float bestDist;
  int   rivalDenomIndex;   // pecahan lain yang mirip (jika AMBIGUOUS)
  float rivalDist;
};

// ─── Variabel Global ──────────────────────────────────
long totalSaldo = 0;
unsigned long lastKertasTime = 0;

// State tombol reset fisik (dipakai buat logika "tahan lama")
bool          btnDitekan      = false;
unsigned long btnMulaiTekan   = 0;
bool          btnResetTerpicu = false;
int           btnSisaDetikLcd = -1;

// ─────────────────────────────────────────────────────
//  BUZZER PASIF - Manual PWM
// ─────────────────────────────────────────────────────
void playTone(int freq, int durasi) {
  if (freq <= 0) { delay(durasi); return; }
  long halfUs = 1000000L / freq / 2;
  long endMs  = millis() + durasi;
  while (millis() < endMs) {
    digitalWrite(BUZZER_PIN, HIGH);
    delayMicroseconds(halfUs);
    digitalWrite(BUZZER_PIN, LOW);
    delayMicroseconds(halfUs);
  }
  digitalWrite(BUZZER_PIN, LOW);
}

void beepStartup() {
  playTone(523, 120); delay(40);
  playTone(659, 120); delay(40);
  playTone(784, 200);
}

void beepSukses() {
  playTone(800,  70); delay(30);
  playTone(1000, 70); delay(30);
  playTone(1200, 70); delay(30);
  playTone(1500, 180);
}

void beepGagal() {
  playTone(300, 200); delay(60);
  playTone(300, 200);
}

// Beep khusus untuk kasus AMBIGU (beda dari "gagal total")
// supaya user tahu ini kasus "mirip", bukan "tidak dikenal"
void beepAmbigu() {
  playTone(600, 120); delay(50);
  playTone(450, 120); delay(50);
  playTone(600, 120);
}

void beepReset() {
  playTone(400, 600);
}

// ─────────────────────────────────────────────────────
//  EEPROM
// ─────────────────────────────────────────────────────
void saveSaldo() {
  EEPROM.put(EEPROM_ADDR, totalSaldo);
  EEPROM.commit();
}

void loadSaldo() {
  long saved = 0;
  EEPROM.get(EEPROM_ADDR, saved);
  if (saved < 0 || saved > 100000000L) saved = 0;
  totalSaldo = saved;
}

// ─────────────────────────────────────────────────────
//  LCD
// ─────────────────────────────────────────────────────
String formatRupiah(long nilai) {
  String s = String(nilai), result = "";
  int len = s.length();
  for (int i = 0; i < len; i++) {
    result += s[i];
    int rem = len - i - 1;
    if (rem > 0 && rem % 3 == 0) result += '.';
  }
  return result;
}

void tampilkanSaldo() {
  lcd.clear();
  lcd.setCursor(0, 0); lcd.print("Saldo Celengan:");
  lcd.setCursor(0, 1);
  String s = "Rp" + formatRupiah(totalSaldo);
  if (s.length() > 16) s = s.substring(0, 16);
  lcd.print(s);
}

void tampilkanNominal(const char* nama, long nilai) {
  lcd.clear();
  lcd.setCursor(0, 0);
  String b1 = "[Masuk] " ;
  if (b1.length() > 16) b1 = b1.substring(0, 16);
  lcd.print(b1);
  lcd.setCursor(0, 1);
  lcd.print("+" + formatRupiah(nilai));
}

void tampilkanTidakDikenal() {
  lcd.clear();
  lcd.setCursor(0, 0); lcd.print(" Tidak Dikenal  ");
  lcd.setCursor(0, 1); lcd.print("  Coba lagi...  ");
}

// Warning khusus ketika warna ambigu (mirip 2 pecahan)
void tampilkanAmbigu(const char* nama1, const char* nama2) {
  lcd.clear();
  lcd.setCursor(0, 0); lcd.print("Mirip uang lain!");
  lcd.setCursor(0, 1);
  String b2 = "Coba sisi lain";
  if (b2.length() > 16) b2 = b2.substring(0, 16);
  lcd.print(b2);
}

// ─────────────────────────────────────────────────────
//  RESET SALDO (fungsi bersama - dipanggil dari Serial 'R'
//  MAUPUN dari tombol reset fisik, supaya logikanya cuma
//  ditulis 1x dan konsisten dari mana pun dipicunya)
// ─────────────────────────────────────────────────────
void lakukanResetSaldo() {
  totalSaldo = 0;
  saveSaldo();
  Serial.println("[RESET] Saldo direset ke Rp 0");
  lcd.clear();
  lcd.setCursor(0, 0); lcd.print("  SALDO DIRESET ");
  lcd.setCursor(0, 1); lcd.print("     Rp 0       ");
  beepReset();
  delay(1500);
  tampilkanSaldo();
}

// ─────────────────────────────────────────────────────
//  TCS3200 - BACA CHANNEL DENGAN MEDIAN
// ─────────────────────────────────────────────────────
int bacaChannelMedian(int s2val, int s3val) {
  digitalWrite(TCS_S2, s2val);
  digitalWrite(TCS_S3, s3val);
  delay(CHANNEL_DELAY_MS);

  int vals[NUM_SAMPLES];
  for (int i = 0; i < NUM_SAMPLES; i++) {
    int v = pulseIn(TCS_OUT, LOW, 12000);
    vals[i] = (v == 0) ? 9999 : v;
    delay(SAMPLE_INTERVAL_MS);
  }

  // Bubble sort → ambil median
  for (int i = 0; i < NUM_SAMPLES - 1; i++)
    for (int j = i + 1; j < NUM_SAMPLES; j++)
      if (vals[i] > vals[j]) { int t = vals[i]; vals[i] = vals[j]; vals[j] = t; }

  return vals[NUM_SAMPLES / 2];
}

// Cek keberadaan objek lewat channel Clear (tanpa filter warna).
// Dipanggil SEKALI per proses deteksi (bukan diulang tiap kali
// baca RGB) - ini yang menghemat waktu, karena sebelumnya channel
// Clear ikut dibaca ulang di setiap 1 dari MULTI_READ percobaan,
// padahal cukup dicek sekali di awal saja.
bool adaObjekDiSensor() {
  int clearRaw = bacaChannelMedian(HIGH, LOW);
  if (DEBUG_CLEAR) {
    Serial.print("[Clear] raw="); Serial.println(clearRaw);
  }
  return (clearRaw <= AMBANG_KOSONG);
}

// Baca R/G/B & konversi ke persentase. TIDAK cek Clear di sini -
// pemanggil (bacaWarnaRataRata) sudah mengecek keberadaan objek
// duluan lewat adaObjekDiSensor() sebelum memanggil ini.
ColorReading bacaWarna() {
  int r = bacaChannelMedian(LOW,  LOW);
  int g = bacaChannelMedian(HIGH, HIGH);
  int b = bacaChannelMedian(LOW,  HIGH);

  ColorReading c = {0, 0, 0};
  float total = r + g + b;
  if (total > 0 && total < 30000) {  // sanity check
    c.r = (r / total) * 100.0;
    c.g = (g / total) * 100.0;
    c.b = (b / total) * 100.0;
  }
  return c;
}

// Baca warna rata-rata dari beberapa kali pembacaan.
// Return valid=false kalau tidak ada objek (sensor "kosong") -
// dicek SEKALI di awal lewat channel Clear, bukan berulang tiap
// iterasi, supaya lebih cepat.
ColorReading bacaWarnaRataRata(bool &valid) {
  if (!adaObjekDiSensor()) {
    valid = false;
    ColorReading kosong = {0, 0, 0};
    return kosong;
  }

  float sumR = 0, sumG = 0, sumB = 0;
  int validRead = 0;

  for (int i = 0; i < MULTI_READ; i++) {
    ColorReading c = bacaWarna();
    if (c.r == 0 && c.g == 0 && c.b == 0) continue;  // pembacaan gagal
    sumR += c.r; sumG += c.g; sumB += c.b;
    validRead++;
    delay(20);
  }

  ColorReading avg = {0, 0, 0};
  if (validRead < (MULTI_READ / 2 + 1)) {
    valid = false;
    return avg;
  }

  avg.r = sumR / validRead;
  avg.g = sumG / validRead;
  avg.b = sumB / validRead;
  valid = true;
  return avg;
}

float jarakBerbobot(float pR, float pG, float pB, const BillSample &s) {
  return sqrt(
    pow(WEIGHT_R * (pR - s.r_pct), 2) +
    pow(WEIGHT_G * (pG - s.g_pct), 2) +
    pow(WEIGHT_B * (pB - s.b_pct), 2)
  );
}

// ─────────────────────────────────────────────────────
//  DETEKSI UANG - MULTI-SAMPLE NEAREST NEIGHBOR + ANTI-AMBIGU
//
//  1. Cari SAMPLE (dari pecahan manapun) yang paling dekat -> pemenang
//  2. Cari sample terdekat dari PECAHAN LAIN -> rival
//  3. Kalau bestDist > MAX_MATCH_DISTANCE     -> UNKNOWN
//  4. Kalau (rivalDist - bestDist) < AMBIGUITY_MARGIN -> AMBIGUOUS
//  5. Selain itu -> dikenali sebagai pecahan pemenang
// ─────────────────────────────────────────────────────
DetectResult deteksiUangKertas() {
  DetectResult res = { STATUS_EMPTY, -1, 999999.0, -1, 999999.0 };

  bool valid = false;
  ColorReading avg = bacaWarnaRataRata(valid);
  if (!valid) {
    res.status = STATUS_EMPTY;
    return res;
  }

  float pR = avg.r, pG = avg.g, pB = avg.b;

  Serial.print("[Sensor] R%="); Serial.print(pR, 2);
  Serial.print(" G%="); Serial.print(pG, 2);
  Serial.print(" B%="); Serial.println(pB, 2);

  // 1) Cari sample pemenang (global, lintas pecahan)
  int   bestSampleIdx = -1;
  float bestDist = 999999.0;

  for (int i = 0; i < NUM_SAMPLES_TOTAL; i++) {
    BillSample &s = samples[i];
    if (s.r_pct == 0 && s.g_pct == 0 && s.b_pct == 0) continue;  // belum dikalibrasi

    float dist = jarakBerbobot(pR, pG, pB, s);
    if (dist < bestDist) {
      bestDist = dist;
      bestSampleIdx = i;
    }
  }

  if (bestSampleIdx == -1) {
    // Tidak ada satupun sample yang terkalibrasi
    res.status = STATUS_UNKNOWN;
    return res;
  }

  int winnerDenom = samples[bestSampleIdx].denomIndex;

  // 2) Cari rival terbaik dari pecahan LAIN
  float rivalDist = 999999.0;
  int   rivalDenom = -1;

  for (int i = 0; i < NUM_SAMPLES_TOTAL; i++) {
    BillSample &s = samples[i];
    if (s.denomIndex == winnerDenom) continue;
    if (s.r_pct == 0 && s.g_pct == 0 && s.b_pct == 0) continue;

    float dist = jarakBerbobot(pR, pG, pB, s);
    if (dist < rivalDist) {
      rivalDist = dist;
      rivalDenom = s.denomIndex;
    }
  }

  res.denomIndex = winnerDenom;
  res.bestDist = bestDist;
  res.rivalDenomIndex = rivalDenom;
  res.rivalDist = rivalDist;

  Serial.print("[Best] "); Serial.print(denominations[winnerDenom].name);
  Serial.print(" via sample '"); Serial.print(samples[bestSampleIdx].label);
  Serial.print("' (dist="); Serial.print(bestDist, 2); Serial.println(")");

  if (rivalDenom != -1) {
    Serial.print("[Rival] "); Serial.print(denominations[rivalDenom].name);
    Serial.print(" (dist="); Serial.print(rivalDist, 2); Serial.println(")");
  }

  // 3) Terlalu jauh dari semua sample -> tidak dikenal
  if (bestDist > MAX_MATCH_DISTANCE) {
    res.status = STATUS_UNKNOWN;
    return res;
  }

  // 4) Terlalu dekat dengan pecahan lain -> ambigu, minta scan sisi lain
  if (rivalDenom != -1 && (rivalDist - bestDist) < AMBIGUITY_MARGIN) {
    res.status = STATUS_AMBIGUOUS;
    return res;
  }

  // 5) Dikenali
  res.status = winnerDenom;
  return res;
}

// ─────────────────────────────────────────────────────
//  SETUP
// ─────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(3000);
  Serial.println("=== CELENGAN PINTAR - FINAL (Kode Utama) ===");

  EEPROM.begin(EEPROM_SIZE);
  loadSaldo();

  // LCD
  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0, 0); lcd.print(" Celengan Pintar");
  lcd.setCursor(0, 1); lcd.print("   TDST 2025    ");
  delay(1500);

  // TCS3200
  pinMode(TCS_S0, OUTPUT);
  pinMode(TCS_S1, OUTPUT);
  pinMode(TCS_S2, OUTPUT);
  pinMode(TCS_S3, OUTPUT);
  pinMode(TCS_OUT, INPUT);
  digitalWrite(TCS_S0, HIGH);  // Scaling 20%
  digitalWrite(TCS_S1, LOW);

  // Buzzer
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  // Tombol reset fisik (pull-up internal, aktif LOW)
  pinMode(BUTTON_RESET_PIN, INPUT_PULLUP);

  beepStartup();
  tampilkanSaldo();

  Serial.print("Saldo: Rp "); Serial.println(totalSaldo);
  Serial.println("Perintah Serial: R=reset saldo | S=cek saldo");
  Serial.print("Atau tahan tombol fisik di GPIO"); Serial.print(BUTTON_RESET_PIN);
  Serial.print(" selama "); Serial.print(RESET_HOLD_MS / 1000.0, 1); Serial.println(" detik utk reset");
  Serial.println("(Kalibrasi RGB ada di sketch terpisah: kalibrasi_rgb.ino)");
  Serial.println("=====================================");
}

// ─────────────────────────────────────────────────────
//  LOOP
// ─────────────────────────────────────────────────────
void loop() {
  // Perintah via Serial Monitor
  if (Serial.available()) {
    char cmd = Serial.read();
    if (cmd == 'R' || cmd == 'r') {
      lakukanResetSaldo();
    }
    if (cmd == 'S' || cmd == 's') {
      Serial.print("[INFO] Saldo: Rp "); Serial.println(totalSaldo);
    }
  }

  // ── Tombol reset fisik (tahan ~2 detik utk reset saldo) ──
  bool tombolAktif = (digitalRead(BUTTON_RESET_PIN) == LOW);

  if (tombolAktif) {
    if (!btnDitekan) {
      // baru mulai ditekan
      btnDitekan      = true;
      btnMulaiTekan   = millis();
      btnResetTerpicu = false;
      btnSisaDetikLcd = -1;
    } else if (!btnResetTerpicu) {
      unsigned long lama = millis() - btnMulaiTekan;

      // tampilkan hitung mundur di LCD selama ditahan (cuma
      // update layar kalau angka detiknya berubah, biar tidak
      // flicker/spam I2C)
      if (lama > DEBOUNCE_MS && lama < RESET_HOLD_MS) {
        int sisaDetik = (RESET_HOLD_MS - lama) / 1000 + 1;
        if (sisaDetik != btnSisaDetikLcd) {
          btnSisaDetikLcd = sisaDetik;
          lcd.clear();
          lcd.setCursor(0, 0); lcd.print("Tahan utk reset:");
          lcd.setCursor(0, 1); lcd.print(String(sisaDetik) + " detik lagi..");
        }
      }

      // sudah cukup lama ditahan -> trigger reset
      if (lama >= RESET_HOLD_MS) {
        btnResetTerpicu = true;
        Serial.println("[TOMBOL] Reset dipicu via tombol fisik.");
        lakukanResetSaldo();
      }
    }
  } else {
    // tombol dilepas sebelum cukup lama ditahan -> batalkan,
    // balik ke tampilan saldo normal
    if (btnDitekan && !btnResetTerpicu) {
      tampilkanSaldo();
    }
    btnDitekan = false;
  }

  // Deteksi uang dengan cooldown
  unsigned long now = millis();
  if (now - lastKertasTime > KERTAS_COOLDOWN_MS) {
    DetectResult hasil = deteksiUangKertas();

    if (hasil.status >= 0) {
      lastKertasTime = now;
      int   idx     = hasil.status;
      long  nominal = denominations[idx].value;
      totalSaldo += nominal;
      saveSaldo();

      Serial.print("[OK] "); Serial.print(denominations[idx].name);
      Serial.print(" | Saldo: Rp "); Serial.println(totalSaldo);

      tampilkanNominal(denominations[idx].name, nominal);
      beepSukses();
      delay(2500);
      tampilkanSaldo();

    } else if (hasil.status == STATUS_AMBIGUOUS) {
      lastKertasTime = now;
      const char* n1 = denominations[hasil.denomIndex].name;
      const char* n2 = (hasil.rivalDenomIndex >= 0)
                          ? denominations[hasil.rivalDenomIndex].name
                          : "?";
      Serial.print("[AMBIGU] "); Serial.print(n1);
      Serial.print(" mirip "); Serial.print(n2);
      Serial.print(" (selisih jarak="); Serial.print(hasil.rivalDist - hasil.bestDist, 2);
      Serial.println(") - minta scan sisi lain");

      tampilkanAmbigu(n1, n2);
      beepAmbigu();
      delay(1800);
      tampilkanSaldo();

    } else if (hasil.status == STATUS_UNKNOWN) {
      lastKertasTime = now;
      Serial.println("[??] Tidak dikenal - periksa posisi uang");
      tampilkanTidakDikenal();
      beepGagal();
      delay(1500);
      tampilkanSaldo();
    }
    // STATUS_EMPTY: tidak ada objek, tidak lakukan apa-apa
  }

  delay(50);
}
