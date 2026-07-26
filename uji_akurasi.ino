/*
 * =====================================================
 *   UJI AKURASI KALIBRASI - Celengan Pintar TCS3200
 *   File   : uji_akurasi.ino
 *   Fungsi : Sketch TERPISAH untuk MENGUJI apakah data
 *            samples[] hasil kalibrasi kamu sudah cukup
 *            akurat, SEBELUM dipakai di kode utama
 *            (celengan_utama.ino).
 *
 *   Mikrokontroler : ESP32
 *   Sensor          : TCS3200 (Color Sensor)
 *   Display         : LCD I2C 16x2
 *   Buzzer          : Buzzer Pasif (opsional)
 * =====================================================
 *
 * KONEKSI PIN (sama seperti kode utama & kalibrasi):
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
 * LANGKAH SEBELUM UPLOAD:
 *   1. Salin SEMUA data hasil kalibrasi kamu (baris-baris
 *      { denomIndex, "label", R, G, B }, yang tadi dicetak
 *      Serial Monitor waktu pakai kalibrasi_rgb.ino) ke
 *      array `samples[]` di bawah ini - PERSIS seperti
 *      yang akan kamu taruh di celengan_utama.ino nanti.
 *      (Ini supaya yang diuji benar-benar data final kamu.)
 *
 * CARA PAKAI SETELAH UPLOAD:
 *   Ada 2 mode:
 *
 *   A) MODE BEBAS (default, tanpa pilih apa-apa)
 *      Taruh uang apa saja -> LCD & Serial langsung
 *      menampilkan uang apa yang menurut sistem ini,
 *      lengkap dengan jarak (distance) ke sample terdekat.
 *      Cocok buat ngecek cepat "ini kebaca sebagai apa".
 *
 *   B) MODE UJI TERSTRUKTUR (pakai ground-truth)
 *      1. Kirim digit 0-6 = beri tahu sistem pecahan APA
 *         yang SEBENARNYA akan kamu taruh:
 *           0=Rp1rb 1=Rp2rb 2=Rp5rb 3=Rp10rb
 *           4=Rp20rb 5=Rp50rb 6=Rp100rb
 *      2. Taruh uang pecahan itu (uang FISIK asli, bukan
 *         cuma nebak) di sensor.
 *      3. Sistem otomatis bandingkan hasil deteksi dengan
 *         yang kamu bilang tadi -> LCD & Serial akan bilang
 *         BENAR / SALAH / AMBIGU / TIDAK DIKENAL, dan
 *         statistiknya dicatat.
 *      4. Ulangi utk beberapa lembar & beberapa posisi per
 *         pecahan (makin banyak percobaan, makin valid hasil
 *         ujinya). Ganti digit kapan saja utk ganti pecahan
 *         yang sedang diuji.
 *      5. Kirim 'L' kapan saja utk lihat LAPORAN akurasi
 *         (persentase benar per pecahan + daftar pecahan
 *         yang suka ketuker satu sama lain).
 *      6. Kirim 'X' utk reset semua statistik & balik ke
 *         mode bebas.
 *
 *   KESIMPULAN: kalau laporan (`L`) menunjukkan semua
 *   pecahan akurasinya tinggi (idealnya >90%) dan tidak
 *   ada pasangan yang sering ketuker, data samples[] kamu
 *   sudah siap dipindah ke celengan_utama.ino. Kalau masih
 *   ada yang sering salah/ambigu/ketuker, kembali ke
 *   kalibrasi_rgb.ino untuk menambah titik sample di
 *   pecahan yang bermasalah.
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

// ─── KONFIGURASI SENSOR (samakan dengan kode utama!) ──
#define KERTAS_COOLDOWN_MS  3000
#define CHANNEL_DELAY_MS    80
#define NUM_SAMPLES         9
#define SAMPLE_INTERVAL_MS  15
#define MULTI_READ          5

#define MAX_MATCH_DISTANCE   6.0
#define AMBIGUITY_MARGIN     2.0

#define WEIGHT_R  2.5
#define WEIGHT_G  1.5
#define WEIGHT_B  1.0

#define STATUS_EMPTY      -1
#define STATUS_UNKNOWN    -2
#define STATUS_AMBIGUOUS  -3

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
//  ⚠️ TEMPEL DATA HASIL KALIBRASI KAMU DI SINI ⚠️
//  (samakan persis dengan yang akan kamu taruh di
//   celengan_utama.ino, supaya yang diuji data yang sama)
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
struct ColorReading { float r, g, b; };

struct DetectResult {
  int   status;
  int   denomIndex;
  float bestDist;
  int   rivalDenomIndex;
  float rivalDist;
};

// ─── Statistik uji (kolom tambahan: AMBIGU & TDK_DIKENAL) ──
#define COL_AMBIGU      (NUM_DENOM)
#define COL_TDKDIKENAL  (NUM_DENOM + 1)
#define CONFUSION_COLS  (NUM_DENOM + 2)

int confusionMatrix[7][9];  // [expected][hasil] - 7 pecahan, 9 kolom (7 denom + ambigu + tdk dikenal)
int expectedDenom = -1;     // -1 = mode bebas (tanpa ground-truth)

// ─── Variabel Global ──────────────────────────────────
unsigned long lastKertasTime = 0;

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
  playTone(800, 70); delay(30);
  playTone(1200, 70); delay(30);
  playTone(1600, 150);
}

void beepGagal() {
  playTone(300, 200); delay(60);
  playTone(300, 200);
}

void beepAmbigu() {
  playTone(600, 120); delay(50);
  playTone(450, 120); delay(50);
  playTone(600, 120);
}

void beepReset() {
  playTone(400, 500);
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

  for (int i = 0; i < NUM_SAMPLES - 1; i++)
    for (int j = i + 1; j < NUM_SAMPLES; j++)
      if (vals[i] > vals[j]) { int t = vals[i]; vals[i] = vals[j]; vals[j] = t; }

  return vals[NUM_SAMPLES / 2];
}

ColorReading bacaWarna() {
  int r = bacaChannelMedian(LOW,  LOW);
  int g = bacaChannelMedian(HIGH, HIGH);
  int b = bacaChannelMedian(LOW,  HIGH);

  ColorReading c = {0, 0, 0};
  float total = r + g + b;
  if (total > 0 && total < 30000) {
    c.r = (r / total) * 100.0;
    c.g = (g / total) * 100.0;
    c.b = (b / total) * 100.0;
  }
  return c;
}

ColorReading bacaWarnaRataRata(bool &valid) {
  float sumR = 0, sumG = 0, sumB = 0;
  int validRead = 0;

  for (int i = 0; i < MULTI_READ; i++) {
    ColorReading c = bacaWarna();
    if (c.r == 0 && c.g == 0 && c.b == 0) continue;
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

// Sama persis dengan logika deteksi di kode utama - supaya
// hasil uji ini benar-benar merepresentasikan yang akan
// terjadi nanti di celengan_utama.ino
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

  int   bestSampleIdx = -1;
  float bestDist = 999999.0;

  for (int i = 0; i < NUM_SAMPLES_TOTAL; i++) {
    BillSample &s = samples[i];
    if (s.r_pct == 0 && s.g_pct == 0 && s.b_pct == 0) continue;
    float dist = jarakBerbobot(pR, pG, pB, s);
    if (dist < bestDist) { bestDist = dist; bestSampleIdx = i; }
  }

  if (bestSampleIdx == -1) {
    res.status = STATUS_UNKNOWN;
    return res;
  }

  int winnerDenom = samples[bestSampleIdx].denomIndex;

  float rivalDist = 999999.0;
  int   rivalDenom = -1;

  for (int i = 0; i < NUM_SAMPLES_TOTAL; i++) {
    BillSample &s = samples[i];
    if (s.denomIndex == winnerDenom) continue;
    if (s.r_pct == 0 && s.g_pct == 0 && s.b_pct == 0) continue;
    float dist = jarakBerbobot(pR, pG, pB, s);
    if (dist < rivalDist) { rivalDist = dist; rivalDenom = s.denomIndex; }
  }

  res.denomIndex = winnerDenom;
  res.bestDist = bestDist;
  res.rivalDenomIndex = rivalDenom;
  res.rivalDist = rivalDist;

  Serial.print("[Best] "); Serial.print(denominations[winnerDenom].name);
  Serial.print(" via '"); Serial.print(samples[bestSampleIdx].label);
  Serial.print("' (dist="); Serial.print(bestDist, 2); Serial.println(")");
  if (rivalDenom != -1) {
    Serial.print("[Rival] "); Serial.print(denominations[rivalDenom].name);
    Serial.print(" (dist="); Serial.print(rivalDist, 2);
    Serial.print(", margin="); Serial.print(rivalDist - bestDist, 2); Serial.println(")");
  }

  if (bestDist > MAX_MATCH_DISTANCE) { res.status = STATUS_UNKNOWN; return res; }
  if (rivalDenom != -1 && (rivalDist - bestDist) < AMBIGUITY_MARGIN) { res.status = STATUS_AMBIGUOUS; return res; }

  res.status = winnerDenom;
  return res;
}

// ─────────────────────────────────────────────────────
//  LCD - layar idle
// ─────────────────────────────────────────────────────
void tampilkanIdle() {
  lcd.clear();
  lcd.setCursor(0, 0);
  if (expectedDenom == -1) {
    lcd.print("Mode Bebas");
  } else {
    String s = "Uji: " + String(denominations[expectedDenom].name);
    if (s.length() > 16) s = s.substring(0, 16);
    lcd.print(s);
  }
  lcd.setCursor(0, 1); lcd.print("Taruh uang...");
}

// ─────────────────────────────────────────────────────
//  MODE BEBAS - tampilkan apa saja yang terdeteksi
// ─────────────────────────────────────────────────────
void tampilkanDeteksiBebas(DetectResult &hasil) {
  lcd.clear();
  if (hasil.status >= 0) {
    lcd.setCursor(0, 0); lcd.print("Terdeteksi:");
    String s = String(denominations[hasil.status].name) + " d" + String(hasil.bestDist, 1);
    if (s.length() > 16) s = s.substring(0, 16);
    lcd.setCursor(0, 1); lcd.print(s);
    beepSukses();
  } else if (hasil.status == STATUS_AMBIGUOUS) {
    lcd.setCursor(0, 0); lcd.print("AMBIGU:");
    String s = String(denominations[hasil.denomIndex].name) + "/" + String(denominations[hasil.rivalDenomIndex].name);
    if (s.length() > 16) s = s.substring(0, 16);
    lcd.setCursor(0, 1); lcd.print(s);
    beepAmbigu();
  } else {
    lcd.setCursor(0, 0); lcd.print("Tidak dikenal");
    lcd.setCursor(0, 1); lcd.print("(di luar range)");
    beepGagal();
  }
  delay(2000);
  tampilkanIdle();
}

// ─────────────────────────────────────────────────────
//  MODE UJI TERSTRUKTUR - bandingkan dgn ground-truth
// ─────────────────────────────────────────────────────
void ujiAkurasi(DetectResult &hasil, int expected) {
  lcd.clear();

  if (hasil.status == expected) {
    confusionMatrix[expected][hasil.status]++;
    lcd.setCursor(0, 0); lcd.print("BENAR!");
    String s = denominations[hasil.status].name;
    lcd.setCursor(0, 1); lcd.print(s);
    Serial.print("[UJI-BENAR] "); Serial.println(denominations[expected].name);
    beepSukses();

  } else if (hasil.status >= 0) {
    confusionMatrix[expected][hasil.status]++;
    lcd.setCursor(0, 0); lcd.print("SALAH! jadi:");
    lcd.setCursor(0, 1); lcd.print(denominations[hasil.status].name);
    Serial.print("[UJI-SALAH] harusnya "); Serial.print(denominations[expected].name);
    Serial.print(", terbaca "); Serial.println(denominations[hasil.status].name);
    beepGagal();

  } else if (hasil.status == STATUS_AMBIGUOUS) {
    confusionMatrix[expected][COL_AMBIGU]++;
    lcd.setCursor(0, 0); lcd.print("AMBIGU");
    String s = String(denominations[hasil.denomIndex].name) + "/" + String(denominations[hasil.rivalDenomIndex].name);
    if (s.length() > 16) s = s.substring(0, 16);
    lcd.setCursor(0, 1); lcd.print(s);
    Serial.print("[UJI-AMBIGU] harusnya "); Serial.print(denominations[expected].name);
    Serial.print(", mirip "); Serial.print(denominations[hasil.denomIndex].name);
    Serial.print(" & "); Serial.println(denominations[hasil.rivalDenomIndex].name);
    beepAmbigu();

  } else {
    confusionMatrix[expected][COL_TDKDIKENAL]++;
    lcd.setCursor(0, 0); lcd.print("TDK DIKENAL");
    lcd.setCursor(0, 1); lcd.print("(seharusnya beda)");
    Serial.print("[UJI-TDKDIKENAL] harusnya "); Serial.println(denominations[expected].name);
    beepGagal();
  }

  delay(2000);
  tampilkanIdle();
}

// ─────────────────────────────────────────────────────
//  LAPORAN AKURASI (kirim 'L')
// ─────────────────────────────────────────────────────
void cetakLaporan() {
  Serial.println();
  Serial.println("========== LAPORAN AKURASI ==========");

  bool adaData = false;

  for (int d = 0; d < NUM_DENOM; d++) {
    int total = 0;
    for (int k = 0; k < CONFUSION_COLS; k++) total += confusionMatrix[d][k];
    if (total == 0) continue;  // pecahan ini belum pernah diuji

    adaData = true;
    int benar = confusionMatrix[d][d];
    float persen = (100.0 * benar) / total;

    Serial.print(denominations[d].name);
    Serial.print(" -> benar "); Serial.print(benar);
    Serial.print("/"); Serial.print(total);
    Serial.print(" ("); Serial.print(persen, 1); Serial.println("%)");

    for (int k = 0; k < CONFUSION_COLS; k++) {
      if (k == d || confusionMatrix[d][k] == 0) continue;
      Serial.print("    -> ");
      if (k == COL_AMBIGU)       Serial.print("AMBIGU");
      else if (k == COL_TDKDIKENAL) Serial.print("TIDAK DIKENAL");
      else { Serial.print("ketuker jadi "); Serial.print(denominations[k].name); }
      Serial.print(": "); Serial.print(confusionMatrix[d][k]); Serial.println(" kali");
    }
  }

  if (!adaData) {
    Serial.println("Belum ada data uji. Pilih pecahan (0-6) dulu, lalu taruh uangnya.");
  }

  Serial.println("======================================");
  Serial.println();
}

void resetStatistik() {
  for (int i = 0; i < NUM_DENOM; i++)
    for (int j = 0; j < CONFUSION_COLS; j++)
      confusionMatrix[i][j] = 0;
}

// ─────────────────────────────────────────────────────
//  SETUP
// ─────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(1000);
  resetStatistik();

  Serial.println();
  Serial.println("=== UJI AKURASI KALIBRASI - Celengan Pintar ===");
  Serial.println("0-6=uji pecahan ini | L=laporan akurasi | X=reset & mode bebas");
  Serial.println("(Tanpa pilih apapun = mode bebas, cuma lihat hasil deteksi)");
  Serial.println("0=Rp1rb 1=Rp2rb 2=Rp5rb 3=Rp10rb 4=Rp20rb 5=Rp50rb 6=Rp100rb");
  Serial.println("=================================================");

  lcd.init();
  lcd.backlight();
  tampilkanIdle();

  pinMode(TCS_S0, OUTPUT);
  pinMode(TCS_S1, OUTPUT);
  pinMode(TCS_S2, OUTPUT);
  pinMode(TCS_S3, OUTPUT);
  pinMode(TCS_OUT, INPUT);
  digitalWrite(TCS_S0, HIGH);
  digitalWrite(TCS_S1, LOW);

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
}

// ─────────────────────────────────────────────────────
//  LOOP
// ─────────────────────────────────────────────────────
void loop() {
  if (Serial.available()) {
    char cmd = Serial.read();

    if (cmd >= '0' && cmd <= '6') {
      expectedDenom = cmd - '0';
      Serial.print("[Uji] Sekarang menguji: "); Serial.println(denominations[expectedDenom].name);
      Serial.println("Taruh uang pecahan ini (uang asli) di sensor...");
      tampilkanIdle();
    }

    if (cmd == 'L' || cmd == 'l') {
      cetakLaporan();
    }

    if (cmd == 'X' || cmd == 'x') {
      resetStatistik();
      expectedDenom = -1;
      Serial.println("[Reset] Statistik dihapus, kembali ke mode bebas.");
      beepReset();
      tampilkanIdle();
    }
  }

  unsigned long now = millis();
  if (now - lastKertasTime > KERTAS_COOLDOWN_MS) {
    DetectResult hasil = deteksiUangKertas();
    if (hasil.status == STATUS_EMPTY) return;  // tidak ada objek, tidak lakukan apa-apa

    lastKertasTime = now;

    if (expectedDenom == -1) {
      tampilkanDeteksiBebas(hasil);
    } else {
      ujiAkurasi(hasil, expectedDenom);
    }
  }

  delay(50);
}
