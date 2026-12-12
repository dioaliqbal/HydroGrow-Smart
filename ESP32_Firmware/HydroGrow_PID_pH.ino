/*
 * HydroGrow Smart - Tugas Besar Sistem Kendali dan Mekanika
 * Sistem penetralan pH otomatis dengan 1 pompa lewat relay, ESP32
 *
 * Perangkat:  sensor pH          -> GPIO32
 *             relay pompa        -> GPIO26
 *             LED board          -> GPIO2   (menyala saat pompa ON)
 *             LCD 20x4 I2C 0x3F  -> SDA GPIO21, SCL GPIO22
 *
 * Cara kerja: pompa mengalirkan air NETRAL ke wadah air ASAM (tempat sensor pH)
 * sampai air asam itu ikut menjadi netral (pengenceran).
 *
 * MODE NETRAL (mode saat menyala, kendali on-off):
 *   ASAM   : pH < 5.5   -> pompa NYALA (air netral dialirkan)
 *   NETRAL : pH >= 5.5  -> pompa MATI  (target tercapai)
 *
 * Serial Monitor 115200, line ending "Newline". Ketik: help
 */

#define VERSI "v11 (netral >= 5.5, pompa berdenyut, pH ditahan saat pompa nyala)"

#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Preferences.h>

// ================= PIN & PENGATURAN =================
#define PH_PIN           32
#define RELAY_PIN        26
#define LED_PIN          2
#define RELAY_AKTIF_LOW  false  // modul relay aktif HIGH (terverifikasi: pompa di terminal NO)

// Batas zona pH (mode NETRAL)
const float BATAS_NETRAL = 5.5; // pH < 5.5 -> ASAM -> pompa NYALA ; pH >= 5.5 -> NETRAL -> pompa MATI

// Perubahan zona baru diterima setelah terbaca 3x berturut-turut (3 x 200 ms = 0,6 s),
// agar derau sensor tepat di batas tidak membuat relay cetak-cetek.
const int KONFIRMASI_ZONA = 3;

// Saat pompa/relay menyala, tegangan sensor ikut bergeser (gangguan listrik dari pompa & relay),
// sehingga pH hanya DIPERCAYA saat pompa mati dan sudah tenang. Selama pompa nyala, pH ditahan.
// Mode NETRAL jadi berdenyut: alirkan T_ALIR -> matikan & ukur -> masih ASAM? alirkan lagi.
const unsigned long T_TENANG = 15000;   // jeda setelah pompa mati sebelum pH dipercaya (ms)
const unsigned long T_ALIR   = 5000;   // lama pompa nyala per denyut di mode NETRAL (ms)
const unsigned long T_UKUR   = T_TENANG + 1000;   // mode AUTO/OPENLOOP: minimal pompa mati per jendela
                                                  // (tenang + 1 s membaca) agar pH selalu sempat diukur

LiquidCrystal_I2C lcd(0x3F, 20, 4);
Preferences prefs;

// ================= KALIBRASI pH 2 TITIK (NETRAL + ASAM) =================
// Titik kalibrasi disimpan urut menurut tegangan. Nilai awal = kalibrasi program lomba.
const int KAL_TITIK = 2;
int   nCal = 2;
float calVolt[3] = {1.476, 1.555, 0};
float calPh[3]   = {4.01, 6.86, 0};
// Nilai pH yang DIPAKSAKAN untuk tiap larutan acuan (tidak perlu diketik).
// Urutan: 1) larutan NETRAL, 2) larutan ASAM. pH aslinya harus jelas berbeda.
// ASAM dipaksa 3.50 (di bawah BATAS_NETRAL 5.5) agar larutan asam pasti terbaca ASAM -> pompa nyala.
const float PAKSA_PH[2] = {6.86, 3.50};
const char* NAMA_ACUAN[2] = {"larutan NETRAL", "larutan ASAM"};
const char* NAMA_LCD[2]   = {"NETRAL", "ASAM  "};
float sesiV[3], sesiPh[3];          // titik yang tercatat pada sesi kalibrasi ini
float phTarget = 0;                 // nilai pH larutan acuan yang sedang diukur
bool kalibrasi = false;

#define HIST_N 100                  // 100 x 200 ms = 20 detik terakhir
float hist[HIST_N];
int hIdx = 0, hCnt = 0;
float kalMean = 0, kalSd = 1, kalTren = 1;
int kalLangkah = 0;                 // jumlah titik yang sudah tercatat pada sesi ini
bool kalStabil = false, kalSudahPindah = true;
bool kalJeda = true;                // true = menunggu "lanjut" (probe sedang dibilas/dikeringkan)
unsigned long stabilSejak = 0;
const unsigned long LAMA_STABIL = 5000;
const float BATAS_TREN   = 0.00008; // tren < 0,08 mV/s = sudah tidak bergerak
const float BATAS_GOYANG = 0.0080;  // goyangan < 8 mV
const float BATAS_PINDAH = 0.0030;  // tegangan acuan berikutnya harus beda > 3 mV dari titik sebelumnya
const float KEMIRINGAN_MIN = 0.003; // kalibrasi ditolak bila < 3 mV per 1 pH (beda < ~10 mV, larutan terlalu mirip)

// ================= PID (mode AUTO) =================
float sp = 5.5, Kp = 60, Ki = 0.01, Kd = 600;
const float TA = 1.0;               // periode sampling PID (s)
const unsigned long W = 20000;      // jendela relay time-proportional 20 s
float e = 0, ePrev = 0, P = 0, I = 0, D = 0, u = 0;
bool pidAwal = true;

// ================= STATUS =================
enum { MANUAL, AUTO, OPENLOOP, NETRAL };
int mode = NETRAL;

enum { Z_ASAM, Z_NETRAL };
int zona = Z_NETRAL;                // zona terkonfirmasi
int zonaCalon = Z_NETRAL, zonaHitung = 0;
bool phSiap = false;

bool pompaOn = false, pompaManual = false;
unsigned long tMulaiKoreksi = 0;    // kapan pompa mulai menyala
float lamaKeNetral = -1;            // lama koreksi terakhir sampai netral (s)

float olDuty = 0;
float ph = 7.0, volt = 0;
float phMentah = 7.0;               // pH dari pembacaan terakhir (bisa terganggu saat pompa nyala)
bool phDitahan = false;             // true = pompa nyala / belum tenang, ph = nilai terakhir yang sah
int nSah = 0;                       // jumlah pembacaan sah sejak pompa terakhir mati
unsigned long tPompaBerubah = 0;
bool koreksiAktif = false;

bool logOn = false;
unsigned long logT0 = 0;
char event = 0;                     // S = step, O = open-loop, D = gangguan, X = stop
int ujiPending = 0;
float ujiNilai = 0;
unsigned long ujiMulai = 0, baseline = 10000;

unsigned long tBaca = 0, tPID = 0, tLCD = 0, tStatus = 0, tJendela = 0;
bool sudahOffDiJendela = false;

const char* namaMode() {
  return mode == AUTO ? "AUTO" : mode == OPENLOOP ? "OPENLOOP" : mode == NETRAL ? "NETRAL" : "MANUAL";
}
const char* namaZona(int z) { return z == Z_ASAM ? "ASAM" : "NETRAL"; }
int zonaDari(float p) { return p < BATAS_NETRAL ? Z_ASAM : Z_NETRAL; }

// ================= SENSOR pH =================
float bacaTegangan() {
  int buf[30];
  for (int i = 0; i < 30; i++) { buf[i] = analogRead(PH_PIN); delay(2); }
  for (int i = 0; i < 29; i++)                      // urutkan, buang 5 terkecil & 5 terbesar
    for (int j = i + 1; j < 30; j++)
      if (buf[i] > buf[j]) { int t = buf[i]; buf[i] = buf[j]; buf[j] = t; }
  long sum = 0;
  for (int i = 5; i < 25; i++) sum += buf[i];
  return (sum / 20.0) / 4095.0 * 3.3;
}

float teganganKePH(float v) {
  // interpolasi linear antar titik kalibrasi terdekat (2 titik = satu garis, 3 titik = dua segmen)
  int i = (nCal == 3 && v > calVolt[1]) ? 1 : 0;
  float hasil = calPh[i] + (calPh[i + 1] - calPh[i]) / (calVolt[i + 1] - calVolt[i]) * (v - calVolt[i]);
  return constrain(hasil, 0.0, 14.0);
}

// ================= RELAY =================
void setPompa(bool on) {
  if (on != pompaOn) { tPompaBerubah = millis(); if (!on) nSah = 0; }
  pompaOn = on;
  digitalWrite(RELAY_PIN, (on == RELAY_AKTIF_LOW) ? LOW : HIGH);
  digitalWrite(LED_PIN, on ? HIGH : LOW);
}

// ================= PID DISKRIT =================
// u = Kp*e + Ki*Ta*sum(e) + Kd*(e - e_sebelum)/Ta,  e = setpoint - pH,  u dibatasi 0..100
// pH di bawah setpoint (terlalu asam) -> e positif -> pompa mengalirkan air netral lebih lama.
void hitungPID() {
  e = sp - ph;
  P = Kp * e;
  D = pidAwal ? 0 : Kd * (e - ePrev) / TA;
  float Ibaru = I + Ki * TA * e;
  float total = P + Ibaru + D;
  if (!((total > 100 && e > 0) || (total < 0 && e < 0))) I = Ibaru;   // anti-windup
  u = constrain(P + I + D, 0, 100);
  ePrev = e;
  pidAwal = false;
}

void gantiMode(int m) {
  mode = m;
  I = 0; pidAwal = true; u = 0;
  pompaManual = false; koreksiAktif = false;
  tJendela = millis(); sudahOffDiJendela = false;
}

// ================= LCD =================
void tampilLCD() {
  char baris[21];
  lcd.setCursor(0, 0);
  lcd.print(kalibrasi ? "   KALIBRASI pH     " : "  HYDROGROW PID pH  ");
  if (kalibrasi) {
    if (kalJeda) snprintf(baris, 21, "%s: ketik lanjut", NAMA_LCD[kalLangkah]);
    else         snprintf(baris, 21, "%s = pH %5.2f  ", NAMA_LCD[kalLangkah], phTarget);
    lcd.setCursor(0, 1); lcd.print(baris);
    if (kalJeda)              snprintf(baris, 21, "V:%.4f  JEDA      ", volt);
    else if (hCnt < HIST_N)   snprintf(baris, 21, "V:%.4f membaca %d%%", volt, hCnt);
    else if (!kalSudahPindah) snprintf(baris, 21, "Sama dgn acuan lalu ");
    else if (kalStabil)       snprintf(baris, 21, "V:%.4f STABIL %lus", kalMean, (millis() - stabilSejak) / 1000);
    else                      snprintf(baris, 21, "V:%.4f tunggu...  ", kalMean);
    lcd.setCursor(0, 2); lcd.print(baris);
    snprintf(baris, 21, "Tercatat: %d titik   ", kalLangkah);
    lcd.setCursor(0, 3); lcd.print(baris);
    return;
  }
  lcd.setCursor(0, 1);
  lcd.print(mode == AUTO ? "===== OTOMATIS =====" : mode == OPENLOOP ? "==== OPEN-LOOP =====" :
            mode == NETRAL ? "=== MODE NETRAL ====" : "====== MANUAL ======");
  if (mode == AUTO) snprintf(baris, 21, "pH:%5.2f SP:%4.2f    ", ph, sp);
  else              snprintf(baris, 21, "pH:%5.2f%c %-6s    ", ph, phDitahan ? '*' : ' ', namaZona(zona));
  lcd.setCursor(0, 2); lcd.print(baris);
  if (pompaOn)                snprintf(baris, 21, "POMPA:ON  t=%4lus   ", (millis() - tMulaiKoreksi) / 1000);
  else if (koreksiAktif && mode == NETRAL)
                              snprintf(baris, 21, "POMPA:JEDA t=%4lus  ", (millis() - tMulaiKoreksi) / 1000);
  else if (lamaKeNetral >= 0) snprintf(baris, 21, "POMPA:OFF last%4.0fs ", lamaKeNetral);
  else                        snprintf(baris, 21, "POMPA:OFF           ");
  lcd.setCursor(0, 3); lcd.print(baris);
}

// ================= LOG CSV (untuk Bab 3) =================
void cetakLog() {
  if (!logOn) { event = 0; return; }
  Serial.printf("%.1f,%s,%c,%.2f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.1f,%d,%d,%.3f,%.4f,%.3f,%lu\n",
                (millis() - logT0) / 1000.0, namaMode(), event ? event : ' ', sp, phMentah, ph, e, P, I, D, u,
                pompaOn ? 1 : 0, zona, Kp, Ki, Kd, W / 1000);
  event = 0;
}

void mulaiLog() {
  logOn = true;
  logT0 = millis();
  Serial.println("t_s,mode,event,sp,ph_raw,ph,e,p,i,d,u_pct,relay,interlock,kp,ki,kd,win_s");
}

// ================= KALIBRASI =================
void cetakKalibrasi() {
  Serial.printf("# Kalibrasi aktif (%d titik):", nCal);
  for (int i = 0; i < nCal; i++) Serial.printf("  pH %.2f = %.4f V", calPh[i], calVolt[i]);
  Serial.println();
  for (int i = 0; i + 1 < nCal; i++)
    Serial.printf("#   kemiringan pH %.2f-%.2f: %.1f mV/pH\n", calPh[i], calPh[i + 1],
                  (calVolt[i + 1] - calVolt[i]) * 1000 / (calPh[i + 1] - calPh[i]));
}

void simpanKalibrasi() {
  int n = kalLangkah;
  if (n < 2) { Serial.println("# DITOLAK: minimal 2 larutan acuan."); return; }
  float v[3], p[3];
  for (int i = 0; i < n; i++) { v[i] = sesiV[i]; p[i] = sesiPh[i]; }
  for (int i = 0; i < n - 1; i++)                       // urutkan menurut tegangan
    for (int j = i + 1; j < n; j++)
      if (v[j] < v[i]) { float t = v[i]; v[i] = v[j]; v[j] = t; t = p[i]; p[i] = p[j]; p[j] = t; }
  // pH harus berubah searah dengan tegangan (semua naik atau semua turun)
  bool naik = p[1] > p[0];
  for (int i = 0; i + 1 < n; i++) {
    if ((p[i + 1] > p[i]) != naik) {
      Serial.println("# DITOLAK: urutan tegangan tidak cocok. Ulangi: kal");
      return;
    }
    float kemiringan = (v[i + 1] - v[i]) / fabs(p[i + 1] - p[i]);
    if (kemiringan < KEMIRINGAN_MIN) {
      Serial.printf("# DITOLAK: tegangan larutan NETRAL dan ASAM hanya beda %.1f mV (%.1f mV per pH).\n",
                    (v[i + 1] - v[i]) * 1000, kemiringan * 1000);
      Serial.printf("#   Minimal 3 mV per pH. Dengan beda sekecil ini, goyangan 1 mV saja = %.1f pH.\n", 1.0 / (kemiringan * 1000));
      Serial.println("#   pH asli kedua larutan terlalu mirip: pakai larutan asam yang lebih kuat (cuka), lalu ulangi: kal");
      return;
    }
  }
  nCal = n;
  for (int i = 0; i < n; i++) { calVolt[i] = v[i]; calPh[i] = p[i]; }
  prefs.begin("phcal2", false);
  prefs.putInt("n", nCal);
  prefs.putFloat("v0", calVolt[0]); prefs.putFloat("v1", calVolt[1]); prefs.putFloat("v2", calVolt[2]);
  prefs.putFloat("p0", calPh[0]);   prefs.putFloat("p1", calPh[1]);   prefs.putFloat("p2", calPh[2]);
  prefs.end();
  kalibrasi = false;
  gantiMode(NETRAL);
  Serial.println("# ===== KALIBRASI TERSIMPAN =====");
  cetakKalibrasi();
  Serial.printf("#   kepekaan: goyangan 1 mV = %.2f pH\n", fabs(calPh[1] - calPh[0]) / ((calVolt[1] - calVolt[0]) * 1000));
  Serial.println("# kembali ke mode NETRAL");
}

void langkahBerikut() {
  kalJeda = true;
  hCnt = 0; stabilSejak = 0;
  Serial.println("# ---------------------------------------------------------------");
  if (kalLangkah > 0) Serial.println("# JEDA. Angkat probe, bilas dengan aquades, keringkan pelan dengan tisu.");
  Serial.printf("# >> Celup probe ke %s (dianggap pH %.2f), lalu ketik: lanjut\n",
                NAMA_ACUAN[kalLangkah], PAKSA_PH[kalLangkah]);
}

void catatTitik(float v) {
  sesiV[kalLangkah] = v;
  sesiPh[kalLangkah] = phTarget;
  Serial.printf("# TERCATAT: %s = pH %.2f = %.4f V\n", NAMA_ACUAN[kalLangkah], phTarget, v);
  kalLangkah++;
  if (kalLangkah >= KAL_TITIK) simpanKalibrasi();
  else langkahBerikut();
}

void kalibrasiOtomatis(unsigned long now) {
  if (kalLangkah >= KAL_TITIK || kalJeda) return;
  hist[hIdx] = volt;
  hIdx = (hIdx + 1) % HIST_N;
  if (hCnt < HIST_N) { hCnt++; kalStabil = false; stabilSejak = 0; kalMean = volt; return; }

  float jumlah = 0, kuadrat = 0;
  for (int i = 0; i < HIST_N; i++) { float v = hist[i]; jumlah += v; kuadrat += v * v; }
  kalMean = jumlah / HIST_N;
  kalSd = sqrt(max(0.0f, kuadrat / HIST_N - kalMean * kalMean));
  float sxy = 0, sxx = 0, tengah = (HIST_N - 1) / 2.0;
  for (int i = 0; i < HIST_N; i++) {
    float x = (i - tengah) * 0.2;
    sxy += x * (hist[(hIdx + i) % HIST_N] - kalMean);
    sxx += x * x;
  }
  kalTren = sxy / sxx;

  kalSudahPindah = true;                              // harus beda dari semua titik yang sudah tercatat
  for (int i = 0; i < kalLangkah; i++) if (fabs(kalMean - sesiV[i]) <= BATAS_PINDAH) kalSudahPindah = false;
  kalStabil = fabs(kalTren) < BATAS_TREN && kalSd < BATAS_GOYANG;
  if (!kalStabil || !kalSudahPindah) { stabilSejak = 0; return; }
  if (stabilSejak == 0) stabilSejak = now;
  if (now - stabilSejak < LAMA_STABIL) return;
  catatTitik(kalMean);
}

float rataTegangan() {
  float s = 0;
  for (int i = 0; i < 15; i++) { s += bacaTegangan(); delay(150); }
  return s / 15;
}

// ================= PERINTAH SERIAL =================
void bantuan() {
  Serial.println("# Firmware " VERSI);
  Serial.println("# ---------------- PERINTAH ----------------");
  Serial.println("# mode netral : pompa NYALA saat ASAM (pH<5.5), MATI saat NETRAL (pH>=5.5)");
  Serial.println("# mode auto   : kendali PID, pompa mengalirkan air netral sampai pH naik ke setpoint");
  Serial.println("# mode manual : pompa hanya lewat pump on/off");
  Serial.println("# pump on | pump off        : pompa manual (mode MANUAL)");
  Serial.println("# sp 5.5 | kp 60 | ki 0.01 | kd 600 : setpoint & gain PID");
  Serial.println("# step 5.5   : uji step PID (baseline 10 s), log CSV otomatis");
  Serial.println("# ol 50      : uji open-loop duty 50 %, log CSV otomatis");
  Serial.println("# log on | log off : rekam / berhenti rekam data CSV (mode apa pun)");
  Serial.println("# mark       : tandai saat gangguan diberikan");
  Serial.println("# stop       : hentikan uji, kembali ke mode NETRAL");
  Serial.println("# kal                : mulai kalibrasi 2 titik (netral -> asam)");
  Serial.println("# lanjut             : ukur larutan acuan berikutnya");
  Serial.println("# catat              : catat sekarang tanpa menunggu stabil (cadangan)");
  Serial.println("# kal batal | kal lihat | kal default");
}

void perintah(String s) {
  s.trim();
  s.toLowerCase();
  int spasi = s.indexOf(' ');
  String cmd = spasi < 0 ? s : s.substring(0, spasi);
  String arg = spasi < 0 ? "" : s.substring(spasi + 1);
  float v = arg.toFloat();

  if (cmd == "help") bantuan();
  else if (cmd == "mode") {
    gantiMode(arg == "auto" ? AUTO : arg == "netral" ? NETRAL : MANUAL);
    Serial.printf("# mode = %s\n", namaMode());
  }
  else if (cmd == "pump") {
    if (mode != MANUAL) Serial.println("# pompa manual hanya di mode MANUAL (ketik: mode manual)");
    else { pompaManual = (arg == "on"); Serial.printf("# pompa manual = %s\n", pompaManual ? "ON" : "OFF"); }
  }
  else if (cmd == "sp") sp = v;
  else if (cmd == "kp") Kp = v;
  else if (cmd == "ki") Ki = v;
  else if (cmd == "kd") Kd = v;
  else if (cmd == "step" || cmd == "ol") {
    gantiMode(MANUAL);
    ujiPending = (cmd == "step") ? 1 : 2;
    ujiNilai = v;
    ujiMulai = millis();
    mulaiLog();
    Serial.println("# baseline 10 detik, lalu uji dimulai");
  }
  else if (cmd == "log") { if (arg == "on") mulaiLog(); else { logOn = false; Serial.println("# log berhenti"); } }
  else if (cmd == "mark") event = 'D';
  else if (cmd == "stop") {
    ujiPending = 0; event = 'X'; cetakLog(); logOn = false;
    gantiMode(NETRAL);
    Serial.println("# uji dihentikan, kembali ke mode NETRAL");
  }
  else if (cmd == "lanjut") {
    if (!kalibrasi || kalLangkah >= KAL_TITIK) { Serial.println("# tidak sedang kalibrasi (ketik: kal)"); return; }
    phTarget = PAKSA_PH[kalLangkah];
    kalJeda = false; hCnt = 0; stabilSejak = 0;
    Serial.printf("# Mengukur %s (dipaksa pH %.2f)... diamkan probe (20 detik, lalu tunggu stabil)\n",
                  NAMA_ACUAN[kalLangkah], phTarget);
  }
  else if (cmd == "catat") {                          // cadangan: catat sekarang tanpa menunggu stabil
    if (!kalibrasi || kalJeda) { Serial.println("# ketik dulu: lanjut"); return; }
    Serial.println("# mengukur rata-rata 3 detik, jangan gerakkan probe...");
    catatTitik(rataTegangan());
  }
  else if (cmd == "kal") {
    if (arg == "") {
      gantiMode(MANUAL); kalibrasi = true; logOn = false;
      kalLangkah = 0;
      Serial.println("# ===== MODE KALIBRASI (pompa dikunci) =====");
      Serial.println("# Urutan: larutan NETRAL = pH 6.86 -> larutan ASAM = pH 3.50");
      Serial.println("# Tiap larutan: celup probe, ketik 'lanjut', diamkan; tercatat sendiri saat stabil, lalu JEDA.");
      Serial.println("# Tersimpan otomatis setelah larutan ASAM. Keluar: kal batal");
      langkahBerikut();
    }
    else if (arg == "batal") { kalibrasi = false; gantiMode(NETRAL); Serial.println("# kalibrasi dibatalkan, kalibrasi lama tetap dipakai"); }
    else if (arg == "lihat") cetakKalibrasi();
    else if (arg == "default") {
      nCal = 2;
      calVolt[0] = 1.476; calVolt[1] = 1.555;
      calPh[0] = 4.01;    calPh[1] = 6.86;
      prefs.begin("phcal2", false); prefs.clear(); prefs.end();
      Serial.println("# kembali ke kalibrasi bawaan program");
      cetakKalibrasi();
    }
    else Serial.println("# perintah kalibrasi: kal | lanjut | catat | kal batal | kal lihat | kal default");
  }
  else Serial.println("# perintah tidak dikenal, ketik help");
}

// ================= SETUP =================
void setup() {
  pinMode(RELAY_PIN, OUTPUT);
  pinMode(LED_PIN, OUTPUT);
  setPompa(false);                       // pompa pasti mati saat menyala

  Wire.begin(21, 22);
  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0, 0); lcd.print("  HYDROGROW PID pH  ");
  lcd.setCursor(0, 2); lcd.print("   Connecting....   ");

  Serial.begin(115200);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  Wire.beginTransmission(0x3F);
  if (Wire.endTransmission() != 0) {
    Serial.println("# LCD tidak menjawab di 0x3F. Alamat yang ditemukan:");
    for (byte a = 1; a < 127; a++) {
      Wire.beginTransmission(a);
      if (Wire.endTransmission() == 0) Serial.printf("#   0x%02X  -> ganti lcd(0x3F,...) di atas dengan alamat ini\n", a);
    }
  }

  prefs.begin("phcal2", true);
  if (prefs.getInt("n", 0) == 2) {
    nCal = 2;
    calVolt[0] = prefs.getFloat("v0", calVolt[0]); calVolt[1] = prefs.getFloat("v1", calVolt[1]); calVolt[2] = prefs.getFloat("v2", calVolt[2]);
    calPh[0]   = prefs.getFloat("p0", calPh[0]);   calPh[1]   = prefs.getFloat("p1", calPh[1]);   calPh[2]   = prefs.getFloat("p2", calPh[2]);
  }
  prefs.end();
  cetakKalibrasi();

  delay(2000);
  lcd.clear();
  Serial.println("# Firmware " VERSI);
  Serial.println("# Penetralan pH siap (mode NETRAL). Ketik help");
}

// ================= LOOP =================
void loop() {
  unsigned long now = millis();

  if (Serial.available()) perintah(Serial.readStringUntil('\n'));

  // ---- baca pH tiap 200 ms, tentukan zona (dikonfirmasi 3x berturut-turut) ----
  if (now - tBaca >= 200) {
    tBaca = now;
    volt = bacaTegangan();
    phMentah = teganganKePH(volt);
    phDitahan = pompaOn || (now - tPompaBerubah < T_TENANG);
    if (!phDitahan) {                                     // hanya pembacaan sah yang dipakai
      ph = phMentah;
      if (nSah < 100) nSah++;
      int z = zonaDari(ph);
      if (!phSiap) { zona = zonaCalon = z; zonaHitung = 0; phSiap = true; }
      else if (z == zona) zonaHitung = 0;
      else {
        if (z != zonaCalon) { zonaCalon = z; zonaHitung = 0; }
        if (++zonaHitung >= KONFIRMASI_ZONA) { zona = z; zonaHitung = 0; }
      }
    }
    if (kalibrasi) kalibrasiOtomatis(now);
  }

  // ---- mulai uji setelah baseline 10 s ----
  if (ujiPending && now - ujiMulai >= baseline) {
    if (ujiPending == 1) { sp = ujiNilai; gantiMode(AUTO); event = 'S'; }
    else { gantiMode(OPENLOOP); olDuty = constrain(ujiNilai, 0, 100); event = 'O'; }
    ujiPending = 0;
    tPID = now - 1000;
  }

  // ---- PID / keluaran tiap 1 detik ----
  if (now - tPID >= 1000) {
    tPID = now;
    if (mode == AUTO) hitungPID();
    else if (mode == OPENLOOP) u = olDuty;
    else u = pompaOn ? 100 : 0;
    cetakLog();
  }

  // ---- tentukan pompa ----
  bool nyala;
  if (!phSiap || kalibrasi) nyala = false;
  else if (mode == NETRAL) {                              // ASAM -> alirkan air netral, NETRAL -> mati
    if (pompaOn) nyala = (now - tPompaBerubah < T_ALIR);  // denyut selesai -> matikan untuk mengukur
    else nyala = (zona == Z_ASAM) && nSah >= KONFIRMASI_ZONA;
    if (!pompaOn && koreksiAktif && zona == Z_NETRAL && nSah >= KONFIRMASI_ZONA) {
      koreksiAktif = false;
      lamaKeNetral = (now - tMulaiKoreksi) / 1000.0;
      Serial.printf("# pH %.2f sudah NETRAL -> pompa berhenti. Waktu koreksi: %.1f detik\n", ph, lamaKeNetral);
    }
  }
  else if (mode == MANUAL)  nyala = pompaManual;
  else {                                                  // AUTO / OPENLOOP: time-proportional
    if (now - tJendela >= W) { tJendela = now; sudahOffDiJendela = false; }
    unsigned long tOn = u / 100.0 * W;
    if (tOn < 500) tOn = 0;
    if (tOn > W - T_UKUR) tOn = W - T_UKUR;               // sisakan jeda ukur di tiap jendela
    nyala = !sudahOffDiJendela && (now - tJendela) < tOn;
    if (!nyala && pompaOn) sudahOffDiJendela = true;
  }

  if (nyala != pompaOn) {
    if (nyala) {
      if (!koreksiAktif) { koreksiAktif = true; tMulaiKoreksi = now; }
      Serial.printf("# pH %.2f (%s) -> pompa NYALA %lu detik\n", ph, namaZona(zona),
                    mode == NETRAL ? T_ALIR / 1000 : 0UL);
    } else if (mode == NETRAL) {
      Serial.println("# pompa jeda, mengukur pH...");
    }
    setPompa(nyala);
  }

  // ---- LCD tiap 1 s, status Serial ----
  if (now - tLCD >= 1000) { tLCD = now; tampilLCD(); }
  if (kalibrasi && kalJeda && now - tStatus >= 5000) {
    tStatus = now;
    Serial.printf("# [KAL] JEDA - celup probe ke %s, lalu ketik: lanjut   (V sekarang %.4f)\n",
                  NAMA_ACUAN[kalLangkah], volt);
  }
  else if (kalibrasi && !kalJeda && now - tStatus >= 1000) {
    tStatus = now;
    if (hCnt < HIST_N) Serial.printf("# [KAL] mengumpulkan data 20 detik... (%d%%)  V=%.4f\n", hCnt, volt);
    else
      Serial.printf("# [KAL] acuan pH %.2f | V=%.4f  tren=%+.3f mV/s  goyang=%.1f mV -> %s\n", phTarget,
                    kalMean, kalTren * 1000, kalSd * 1000,
                    !kalSudahPindah ? "tegangan SAMA dengan larutan sebelumnya (< 3 mV), probe sudah dipindah?" :
                    kalStabil ? "STABIL, sedang dicatat..." : "tunggu, masih bergeser");
  }
  else if (!kalibrasi && !logOn && now - tStatus >= 2000) {
    tStatus = now;
    Serial.printf("# V=%.4f  pH=%.2f%s  zona=%s  pompa=%s  mode=%s", volt, ph, phDitahan ? " (ditahan)" : "",
                  namaZona(zona), pompaOn ? "ON" : "OFF", namaMode());
    if (mode == AUTO) Serial.printf("  SP=%.2f u=%.1f%%", sp, u);
    Serial.println();
  }
}
