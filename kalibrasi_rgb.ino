/*
 * =====================================================
 *   KALIBRASI RGB UANG - untuk Celengan Pintar TCS3200
 *   File   : kalibrasi_rgb.ino
 *   Fungsi : Sketch TERPISAH khusus untuk mengambil data
 *            kalibrasi warna tiap pecahan uang.
 *
 *   PENTING: Upload sketch ini SENDIRIAN (bukan bareng
 *   kode utama). Setelah selesai ambil semua data yang
 *   dibutuhkan, upload BALIK kode utama (celengan_utama.ino)
 *   dengan data samples[] yang sudah diperbarui.
 *
 *   Mikrokontroler : ESP32
 *   Sensor          : TCS3200 (Color Sensor)
 *   Display         : LCD I2C 16x2
 *   Buzzer          : Buzzer Pasif (opsional, boleh dilepas)
 * =====================================================
 *
 * KONEKSI PIN (sama seperti kode utama):
 *   TCS3200 S0  → GPIO 14
 *   TCS3200 S1  → GPIO 27
 *   TCS3200 S2  → GPIO 26
 *   TCS3200 S3  → GPIO 25
 *   TCS3200 OUT → GPIO 33
 *   TCS3200 OE  → GND
 *   LCD SDA     → GPIO 21
 *   LCD SCL     → GPIO 22
 *   Buzzer (+)  → GPIO 23   (opsional)
 *
 * CARA PAKAI:
 *   1. Upload sketch INI ke ESP32 (pastikan kode utama
 *      TIDAK ikut ter-upload / tidak ada 2 sketch aktif).
 *   2. Buka Serial Monitor, baud 115200.
 *   3. Kirim angka 0-6 untuk pilih pecahan yang mau
 *      dikalibrasi:
 *        0 = Rp 1.000   1 = Rp 2.000   2 = Rp 5.000
 *        3 = Rp 10.000  4 = Rp 20.000  5 = Rp 50.000
 *        6 = Rp 100.000
 *   4. Taruh & diamkan uang di atas sensor. LCD tampil
 *      live R/G/B%. Begitu LCD tulis "STABIL, rekam..",
 *      sistem OTOMATIS merekam 1 titik sample (rata-rata
 *      dari banyak pembacaan + cek noise, supaya akurat).
 *   5. Geser sedikit uangnya (titik lain: kiri/tengah/
 *      kanan/dll), diamkan lagi -> otomatis rekam titik
 *      berikutnya. Ambil 5-10 titik per lembar, ulangi
 *      untuk 2-3 lembar fisik berbeda kalau ada.
 *   6. Kalau auto-stabil susah terpicu (misal cahaya
 *      ruangan flicker), kirim 'C' kapan saja untuk
 *      PAKSA rekam manual.
 *   7. Tiap sample berhasil, baris siap-copy otomatis
 *      muncul di Serial Monitor, contoh:
 *          { 2, "Titik1", 48.10, 25.30, 26.60 },
 *      COPY semua baris yang muncul ke array `samples[]`
 *      di file kode utama (celengan_utama.ino).
 *   8. Ulangi langkah 3-7 untuk semua pecahan (0-6),
 *      cukup kirim digit baru kapan saja untuk ganti
 *      pecahan yang sedang dikalibrasi.
 *   9. Kalau sudah selesai semua, upload ULANG kode utama
 *      (bukan sketch ini) ke ESP32.
 *
 *  PERINTAH TAMBAHAN:
 *   - Kirim 'R' -> RESET hitungan titik sample utk pecahan
 *     yang lagi dipilih ke 0 (dipakai kalau salah rekam dan
 *     mau ulang dari titik-1 lagi tanpa ganti pecahan).
 *     Kirim digit yang sama lagi juga otomatis mereset ini.
 *   - Kirim 'Q' -> STOP/keluar dari sesi pemilihan pecahan,
 *     balik ke layar "Pilih 0-6". Sketch tetap menyala &
 *     idle, tidak akan merekam apapun sampai kamu pilih
 *     pecahan baru lagi.
 *
 *  CATATAN: sketch ini TIDAK memakai fungsi while(true)
 *  yang menahan loop() selamanya seperti versi lama -
 *  semuanya jalan lewat loop() normal Arduino. Ini lebih
 *  aman untuk ESP32 (menghindari kemungkinan watchdog
 *  reset / Serial Monitor jadi aneh saat mode kalibrasi
 *  dijalankan lama).
 * =====================================================
 */

#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <math.h>

// ─── LCD ──────────────────────────────────────────────
LiquidCrystal_I2C lcd(0x27, 16, 2);  // ganti 0x3F jika LCD tidak muncul

// ─── PIN TCS3200 ──────────────────────────────────────
#define TCS_S0   14
#define TCS_S1   27
#define TCS_S2   26
#define TCS_S3   25
#define TCS_OUT  33

// ─── PIN Buzzer (opsional) ─────────────────────────────
#define BUZZER_PIN 23

// ─── KONFIGURASI SENSOR ───────────────────────────────
#define CHANNEL_DELAY_MS    80
#define NUM_SAMPLES         9     // harus ganjil (untuk median)
#define SAMPLE_INTERVAL_MS  15

// ─── KONFIGURASI KALIBRASI ─────────────────────────────
// Jumlah pembacaan cepat berturut-turut yg dicek konsistensinya
// untuk menentukan uang "sudah diam" (stabil) sebelum auto-rekam.
#define STABILITY_WINDOW      5
// Toleransi selisih (max-min, dalam %) antar pembacaan di window
// supaya dianggap stabil. Naikkan kalau susah ke-trigger "STABIL",
// turunkan kalau sistem merekam padahal uang masih agak goyang.
#define STABILITY_THRESHOLD   1.5
// Jumlah pembacaan mentah yang dirata-rata saat MEREKAM 1 titik
// final (lebih besar = lebih akurat, tapi lebih lama per titik).
#define CALIB_CAPTURE_READS   15
// Standar deviasi (noise) maksimum yang ditoleransi saat merekam.
// Kalau noise lebih besar dari ini -> sample DITOLAK, diminta ulangi.
#define CALIB_STDDEV_MAX      1.8

// ─────────────────────────────────────────────────────
//  DAFTAR PECAHAN (cuma untuk label & pilihan index,
//  TIDAK menyimpan data warna - itu tugas kode utama)
// ─────────────────────────────────────────────────────
struct Denomination { const char* name; };

Denomination denominations[] = {
  { "Rp 1.000"   },  // 0
  { "Rp 2.000"   },  // 1
  { "Rp 5.000"   },  // 2
  { "Rp 10.000"  },  // 3
  { "Rp 20.000"  },  // 4
  { "Rp 50.000"  },  // 5
  { "Rp 100.000" },  // 6
};
const int NUM_DENOM = sizeof(denominations) / sizeof(denominations[0]);

// ─── Struct ───────────────────────────────────────────
struct ColorReading { float r, g, b; };

struct ColorStats {
  float r, g, b;             // rata-rata
  float stdR, stdG, stdB;    // standar deviasi (noise) per channel
  bool  valid;
};

// ─── State kalibrasi (global, dipakai lintas panggilan loop()) ──
int   pilihDenom   = -1;
int   jumlahSample = 0;
float bufR[STABILITY_WINDOW], bufG[STABILITY_WINDOW], bufB[STABILITY_WINDOW];
int   bufCount = 0;

// ─────────────────────────────────────────────────────
//  BUZZER PASIF - Manual PWM (opsional)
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

// Baca warna sekali (cepat) - untuk live preview di LCD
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

// Baca warna berkali-kali (CALIB_CAPTURE_READS) + hitung
// rata-rata & standar deviasi (noise) - dipakai saat MEREKAM
// sample final, supaya hasilnya jauh lebih akurat/stabil
// dibanding cuma 1x baca.
ColorStats bacaWarnaStats() {
  float valsR[CALIB_CAPTURE_READS];
  float valsG[CALIB_CAPTURE_READS];
  float valsB[CALIB_CAPTURE_READS];
  int validCount = 0;

  for (int i = 0; i < CALIB_CAPTURE_READS; i++) {
    ColorReading c = bacaWarna();
    if (c.r == 0 && c.g == 0 && c.b == 0) continue;  // pembacaan gagal, skip
    valsR[validCount] = c.r;
    valsG[validCount] = c.g;
    valsB[validCount] = c.b;
    validCount++;
  }

  ColorStats result = {0, 0, 0, 0, 0, 0, false};
  if (validCount < (CALIB_CAPTURE_READS / 2 + 1)) {
    result.valid = false;
    return result;
  }

  float sumR = 0, sumG = 0, sumB = 0;
  for (int i = 0; i < validCount; i++) {
    sumR += valsR[i]; sumG += valsG[i]; sumB += valsB[i];
  }
  result.r = sumR / validCount;
  result.g = sumG / validCount;
  result.b = sumB / validCount;

  float varR = 0, varG = 0, varB = 0;
  for (int i = 0; i < validCount; i++) {
    varR += pow(valsR[i] - result.r, 2);
    varG += pow(valsG[i] - result.g, 2);
    varB += pow(valsB[i] - result.b, 2);
  }
  result.stdR = sqrt(varR / validCount);
  result.stdG = sqrt(varG / validCount);
  result.stdB = sqrt(varB / validCount);
  result.valid = true;
  return result;
}

// ─────────────────────────────────────────────────────
//  REKAM SATU TITIK SAMPLE
//
//  - Ambil bacaan multi-sample + std dev via bacaWarnaStats()
//  - Kalau gagal baca / noise-nya kegedean -> TOLAK, minta ulangi
//  - Kalau OK -> tampilkan hasil di LCD & cetak baris siap-copy
//    ke Serial Monitor, lalu jumlahSample ditambah
// ─────────────────────────────────────────────────────
void rekamSampleKalibrasi(int denomIdx) {
  lcd.clear();
  lcd.setCursor(0, 0); lcd.print("Merekam...");
  lcd.setCursor(0, 1); lcd.print("Jangan digeser!");

  ColorStats st = bacaWarnaStats();

  if (!st.valid) {
    lcd.clear();
    lcd.setCursor(0, 0); lcd.print("Gagal baca!");
    lcd.setCursor(0, 1); lcd.print("Coba lagi...");
    beepGagal();
    Serial.println("[Ditolak] tidak ada objek terbaca dengan konsisten.");
    delay(1200);
    return;
  }

  float noise = max(st.stdR, max(st.stdG, st.stdB));

  if (noise > CALIB_STDDEV_MAX) {
    lcd.clear();
    lcd.setCursor(0, 0); lcd.print("Kurang stabil!");
    lcd.setCursor(0, 1); lcd.print("Coba lagi...");
    beepGagal();
    Serial.print("[Ditolak] noise terlalu tinggi (std="); Serial.print(noise, 2);
    Serial.println("). Diamkan uang lebih lama lalu ulangi.");
    delay(1200);
    return;
  }

  jumlahSample++;
  String label = "Titik" + String(jumlahSample);

  lcd.clear();
  lcd.setCursor(0, 0); lcd.print("Sample #" + String(jumlahSample) + " OK!");
  String line1 = String(st.r, 1) + " " + String(st.g, 1) + " " + String(st.b, 1);
  if (line1.length() > 16) line1 = line1.substring(0, 16);
  lcd.setCursor(0, 1); lcd.print(line1);

  Serial.print("  { "); Serial.print(denomIdx); Serial.print(", \"");
  Serial.print(label); Serial.print("\", ");
  Serial.print(st.r, 2); Serial.print(", ");
  Serial.print(st.g, 2); Serial.print(", ");
  Serial.print(st.b, 2);
  Serial.print(" },   // noise(std)="); Serial.println(noise, 2);

  beepSukses();
  delay(1200);
}

// ─────────────────────────────────────────────────────
//  SETUP
// ─────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println();
  Serial.println("=== KALIBRASI RGB UANG - Celengan Pintar ===");
  Serial.println("0-6=pilih pecahan | C=paksa rekam | R=reset hitungan | Q=stop/keluar");
  Serial.println("0=Rp1rb 1=Rp2rb 2=Rp5rb 3=Rp10rb 4=Rp20rb 5=Rp50rb 6=Rp100rb");
  Serial.println("=============================================");

  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0, 0); lcd.print("Kalibrasi RGB");
  lcd.setCursor(0, 1); lcd.print("Pilih 0-6 di PC");

  pinMode(TCS_S0, OUTPUT);
  pinMode(TCS_S1, OUTPUT);
  pinMode(TCS_S2, OUTPUT);
  pinMode(TCS_S3, OUTPUT);
  pinMode(TCS_OUT, INPUT);
  digitalWrite(TCS_S0, HIGH);  // Scaling 20%
  digitalWrite(TCS_S1, LOW);

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
}

// ─────────────────────────────────────────────────────
//  LOOP
// ─────────────────────────────────────────────────────
void loop() {
  // ── cek perintah dari Serial Monitor ──
  if (Serial.available()) {
    char cmd = Serial.read();

    if (cmd >= '0' && cmd <= '6') {
      pilihDenom   = cmd - '0';
      jumlahSample = 0;
      bufCount     = 0;
      Serial.print("[Pilih] "); Serial.println(denominations[pilihDenom].name);
      lcd.clear();
    }

    if ((cmd == 'C' || cmd == 'c') && pilihDenom != -1) {
      rekamSampleKalibrasi(pilihDenom);
      bufCount = 0;
    }

    // RESET: hitungan sample utk pecahan yg sedang dipilih dibalikin
    // ke 0 (dipakai kalau mau ulang dari titik-1 lagi tanpa ganti
    // pecahan). Kirim digit yg sama lagi juga akan mereset ini.
    if (cmd == 'R' || cmd == 'r') {
      if (pilihDenom != -1) {
        jumlahSample = 0;
        bufCount     = 0;
        Serial.print("[Reset] Hitungan sample "); Serial.print(denominations[pilihDenom].name);
        Serial.println(" dikembalikan ke 0.");
        lcd.clear();
      } else {
        Serial.println("[Reset] Belum ada pecahan yg dipilih, tidak ada yg direset.");
      }
    }

    // STOP/KELUAR: hentikan sesi kalibrasi yg sedang berjalan, balik
    // ke layar "Pilih 0-6". Sketch tetap jalan (idle), tidak akan
    // auto-merekam apapun sampai kamu pilih pecahan lagi.
    if (cmd == 'Q' || cmd == 'q') {
      Serial.println("[Stop] Keluar dari sesi kalibrasi, kembali idle.");
      pilihDenom   = -1;
      jumlahSample = 0;
      bufCount     = 0;
      lcd.clear();
      lcd.setCursor(0, 0); lcd.print("Kalibrasi RGB");
      lcd.setCursor(0, 1); lcd.print("Pilih 0-6 di PC");
    }
  }

  if (pilihDenom == -1) { delay(80); return; }

  // ── live preview: baca cepat (1x) supaya responsif ──
  ColorReading warna = bacaWarna();
  bool ada = !(warna.r == 0 && warna.g == 0 && warna.b == 0);

  String line0 = String(denominations[pilihDenom].name) + " (" + String(jumlahSample) + "pt)";
  if (line0.length() > 16) line0 = line0.substring(0, 16);
  while (line0.length() < 16) line0 += ' ';
  lcd.setCursor(0, 0); lcd.print(line0);

  if (!ada) {
    lcd.setCursor(0, 1); lcd.print("Taruh uang...   ");
    bufCount = 0;
    return;
  }

  String line1 = "R" + String(warna.r, 0) + " G" + String(warna.g, 0) + " B" + String(warna.b, 0);
  if (line1.length() > 16) line1 = line1.substring(0, 16);
  while (line1.length() < 16) line1 += ' ';
  lcd.setCursor(0, 1); lcd.print(line1);

  // ── buffer stabilitas (sliding window) ──
  if (bufCount < STABILITY_WINDOW) {
    bufR[bufCount] = warna.r; bufG[bufCount] = warna.g; bufB[bufCount] = warna.b;
    bufCount++;
  } else {
    for (int i = 1; i < STABILITY_WINDOW; i++) {
      bufR[i-1] = bufR[i]; bufG[i-1] = bufG[i]; bufB[i-1] = bufB[i];
    }
    bufR[STABILITY_WINDOW-1] = warna.r;
    bufG[STABILITY_WINDOW-1] = warna.g;
    bufB[STABILITY_WINDOW-1] = warna.b;
  }

  // ── cek stabilitas kalau buffer sudah penuh ──
  if (bufCount == STABILITY_WINDOW) {
    float maxR=-999, minR=999, maxG=-999, minG=999, maxB=-999, minB=999;
    for (int i = 0; i < STABILITY_WINDOW; i++) {
      maxR = max(maxR, bufR[i]); minR = min(minR, bufR[i]);
      maxG = max(maxG, bufG[i]); minG = min(minG, bufG[i]);
      maxB = max(maxB, bufB[i]); minB = min(minB, bufB[i]);
    }
    bool stabil = (maxR - minR < STABILITY_THRESHOLD) &&
                  (maxG - minG < STABILITY_THRESHOLD) &&
                  (maxB - minB < STABILITY_THRESHOLD);

    if (stabil) {
      lcd.setCursor(0, 1); lcd.print("STABIL, rekam.. ");
      rekamSampleKalibrasi(pilihDenom);
      bufCount = 0;
      delay(1500);  // jeda supaya sempat geser uang ke titik lain
    }
  }
}
