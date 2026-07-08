// ============================================================
// PRIORITY LOAD CONTROL - PLTS OFF-GRID
// FSM berbasis SoC Baterai | INA219 (DC) + PZEM-004T (AC)
// IoT: Blynk 2.0 | ESP32 FreeRTOS Dual-Core
// ============================================================

#define BLYNK_TEMPLATE_ID   "............."
#define BLYNK_TEMPLATE_NAME "............."
#define BLYNK_AUTH_TOKEN    "............."
#define BLYNK_PRINT Serial

#define WIFI_SSID     "........."
#define WIFI_PASSWORD "........."

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_INA219.h>
#include <PZEM004Tv30.h>
#include <WiFi.h>
#include <BlynkSimpleEsp32.h>

// ==========================================
// PIN RELAY (Low-Trigger)
// ==========================================
const int PIN_SAKELAR_A = 25;
const int PIN_SAKELAR_B = 26;
const int PIN_SAKELAR_C = 27;
const int PIN_SAKELAR_D = 14;

// ==========================================
// PIN PZEM-004T (Hardware Serial2)
// TX PZEM -> GPIO16, RX PZEM -> GPIO17
// ==========================================
#define PZEM_RX_PIN 16
#define PZEM_TX_PIN 17

// ==========================================
// VIRTUAL PIN BLYNK
// ==========================================
#define VPIN_TEGANGAN_DC  V0
#define VPIN_SOC          V1
#define VPIN_TEGANGAN_AC  V2
#define VPIN_ARUS_AC      V3
#define VPIN_DAYA_AC      V4
#define VPIN_FAKTOR_DAYA  V5
#define VPIN_ENERGI_AC    V6
#define VPIN_STATE_FSM    V7
#define VPIN_LABEL_STATE  V8

// ==========================================
// PARAMETER SISTEM
// ==========================================
const float SOC_SIAGA         = 50.0f;
const float SOC_KRITIS        = 30.0f;
const float SOC_DARURAT       = 15.0f;

// Histeresis DIPERBESAR di zona 40-60% (kurva OCV rapat: 0.004V/1% SoC).
// Noise ADC INA219 ~5-10mV = ekuivalen 1-2% SoC di zona ini,
// sehingga histeresis minimal 8% untuk cegah chattering relay.
// Zona 15-30% lebih longgar (0.008V/%) -> 6% cukup.
// Zona <15% paling tidak stabil -> histeresis 10% (recovery berat).
const float HISTERESIS_NORMAL = 8.0f;  // SIAGA->NORMAL  : SoC >= 58% + stabil
const float HISTERESIS_SIAGA  = 6.0f;  // KRITIS->SIAGA  : SoC >= 36% + stabil
const float HISTERESIS_KRITIS = 10.0f; // DARURAT->KRITIS: SoC >= 25% + stabil

const float AMBANG_OVERLOAD   = 250.0f;

// Alpha EMA diperkecil 0.2->0.1: filter lebih agresif karena
// lookup table nonlinear memperkuat sensitivitas di zona curam.
const float ALPHA_FILTER_SOC  = 0.1f;

const unsigned long INTERVAL_BLYNK_RUN  = 10;    // ms — frekuensi Blynk.run()
const unsigned long INTERVAL_TELEMETRI  = 1000;  // ms — kirim data ke Blynk & Serial
const unsigned long INTERVAL_RECONNECT  = 5000;  // ms — jeda antar upaya reconnect

// ==========================================
// STRUKTUR DATA
// ==========================================
struct TelemetriData {
  float teganganDC;
  float persentaseSoC;
  float teganganAC;
  float arusAC;
  float dayaAC;
  float faktorDaya;
  float energiAC;
  int   stateFSM;
  bool  sensorPZEMValid;
} dataSistem;

enum StateSistem {
  STATE_0_NORMAL,
  STATE_1_SIAGA,
  STATE_2_KRITIS,
  STATE_3_DARURAT
};

volatile StateSistem currentState = STATE_0_NORMAL;

// ==========================================
// RTOS & SENSOR OBJECTS
// ==========================================
TaskHandle_t      TaskHandleKontrol;
TaskHandle_t      TaskHandleTelemetri;
SemaphoreHandle_t xMutexData;

Adafruit_INA219 ina219;
PZEM004Tv30     pzem(Serial2, PZEM_RX_PIN, PZEM_TX_PIN);

// ==========================================
// PROTOTYPE
// ==========================================
void vTaskFSMControl(void *pvParameters);
void vTaskIoTCloud(void *pvParameters);
void bacaSensorAktual();
void eksekusiAktuator(bool a, bool b, bool c, bool d);
const char* labelState(StateSistem s);

// ==========================================
// SETUP
// ==========================================
void setup() {
  Serial.begin(115200);
  delay(500); // beri waktu Serial stabil sebelum print pertama

  // --- RELAY: inisialisasi ke posisi MATI ---
  pinMode(PIN_SAKELAR_A, OUTPUT);
  pinMode(PIN_SAKELAR_B, OUTPUT);
  pinMode(PIN_SAKELAR_C, OUTPUT);
  pinMode(PIN_SAKELAR_D, OUTPUT);
  eksekusiAktuator(false, false, false, false);

  // --- INA219 ---
  if (!ina219.begin()) {
    Serial.println("[ERROR] INA219 tidak ditemukan! Cek kabel SDA(GPIO21)/SCL(GPIO22).");
    while (1) { delay(10); }
  }
  ina219.setCalibration_32V_2A();

  // --- INISIALISASI STRUCT (cegah transisi FSM palsu sebelum sensor siap) ---
  dataSistem.teganganDC      = 12.6f;
  dataSistem.persentaseSoC   = 100.0f;
  dataSistem.teganganAC      = 0.0f;
  dataSistem.arusAC          = 0.0f;
  dataSistem.dayaAC          = 0.0f;
  dataSistem.faktorDaya      = 1.0f;
  dataSistem.energiAC        = 0.0f;
  dataSistem.stateFSM        = STATE_0_NORMAL;
  dataSistem.sensorPZEMValid = false;

  // --- MUTEX dibuat SEBELUM WiFi/Blynk ---
  // PENTING: BLYNK_CONNECTED() callback akan terpanggil saat Blynk.begin()
  // berhasil konek. Callback itu memanggil xSemaphoreTake(xMutexData).
  // Jika mutex belum dibuat saat itu, ESP32 crash dan restart loop.
  xMutexData = xSemaphoreCreateMutex();
  if (xMutexData == NULL) {
    Serial.println("[ERROR] Gagal membuat mutex! Halting.");
    while (1) { delay(10); }
  }

  // --- WIFI + BLYNK (non-blocking, timeout 10 detik) ---
  // WiFi.disconnect(true) + delay WAJIB sebelum WiFi.begin() pada ESP32.
  // Alasan: saat restart (software reset, watchdog, atau power glitch),
  // driver WiFi ESP32 mewarisi state dari sesi sebelumnya di RTC memory.
  // Tanpa reset eksplisit ini, WiFi.begin() bisa gagal diam-diam atau
  // mendapat IP 0.0.0.0 — persis gejala yang dialami (harus restart manual).
  // true = hapus SSID+password yang tersimpan di flash juga.
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  delay(300); // beri waktu driver WiFi benar-benar turun

  Serial.println("[WiFi] Menghubungkan ke hotspot...");
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  unsigned long waktuMulai = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - waktuMulai < 10000)) {
    delay(200);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("[WiFi] Terhubung. IP: ");
    Serial.println(WiFi.localIP());
    // Blynk.config() dengan server eksplisit "blynk.cloud" port 80.
    // WAJIB: tanpa parameter server, library Blynk akan mencoba konek
    // ke 0.0.0.0 (IP kosong) jika BLYNK_DEFAULT_HOST tidak terdefinisi
    // di build flags Arduino IDE — menyebabkan reconnect loop selamanya.
    Blynk.config(BLYNK_AUTH_TOKEN, "blynk.cloud", 80);
  } else {
    Serial.println("[WiFi] Gagal terhubung. Sistem jalan LOKAL (FSM aktif, IoT nonaktif).");
    Serial.println("[WiFi] Pastikan: hotspot aktif, band 2.4GHz, SSID/password benar.");
  }

  // --- BUAT TASK RTOS ---
  if (xMutexData != NULL) {
    xTaskCreatePinnedToCore(
      vTaskFSMControl, "TaskFSM",
      4096,              // Stack: cukup untuk FSM + sensor I2C/UART
      NULL, 3,           // Priority 3 — tertinggi, deterministik
      &TaskHandleKontrol, 1  // Core 1
    );
    xTaskCreatePinnedToCore(
      vTaskIoTCloud, "TaskIoT",
      8192,              // Stack 8KB: Blynk.run() butuh ruang lebih besar
      NULL, 1,           // Priority 1 — lebih rendah, toleran delay
      &TaskHandleTelemetri, 0  // Core 0
    );
  }
}

void loop() {
  vTaskDelete(NULL); // loop() tidak digunakan, hapus task idle Arduino
}

// ==========================================
// BLYNK_CONNECTED — sinkronisasi saat app terhubung
// ==========================================
// Callback ini terpanggil oleh Blynk.run() (di dalam vTaskIoTCloud, Core 0).
// Mutex sudah pasti tersedia karena dibuat sebelum WiFi.begin() di setup().
BLYNK_CONNECTED() {
  Serial.println("[Blynk] Terhubung ke server. Sinkronisasi data awal...");

  TelemetriData snap;
  StateSistem   snapState;

  if (xSemaphoreTake(xMutexData, pdMS_TO_TICKS(200)) == pdTRUE) {
    snap      = dataSistem;
    snapState = currentState;
    xSemaphoreGive(xMutexData);

    Blynk.virtualWrite(VPIN_TEGANGAN_DC, snap.teganganDC);
    Blynk.virtualWrite(VPIN_SOC,         snap.persentaseSoC);
    Blynk.virtualWrite(VPIN_TEGANGAN_AC, snap.teganganAC);
    Blynk.virtualWrite(VPIN_ARUS_AC,     snap.arusAC);
    Blynk.virtualWrite(VPIN_DAYA_AC,     snap.dayaAC);
    Blynk.virtualWrite(VPIN_FAKTOR_DAYA, snap.faktorDaya);
    Blynk.virtualWrite(VPIN_ENERGI_AC,   snap.energiAC);
    Blynk.virtualWrite(VPIN_STATE_FSM,   (int)snapState);
    Blynk.virtualWrite(VPIN_LABEL_STATE, labelState(snapState));
  }
}

// ==========================================
// CORE 1 — FSM CONTROL (50ms cycle)
// ==========================================
void vTaskFSMControl(void *pvParameters) {
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = pdMS_TO_TICKS(50);

  for (;;) {
    bacaSensorAktual();

    StateSistem stateUntukAktuator;

    if (xSemaphoreTake(xMutexData, pdMS_TO_TICKS(10)) == pdTRUE) {

      // Proteksi overload AC — berlaku di semua state
      if (dataSistem.dayaAC >= AMBANG_OVERLOAD) {
        if      (currentState == STATE_0_NORMAL) currentState = STATE_1_SIAGA;
        else if (currentState == STATE_1_SIAGA)  currentState = STATE_2_KRITIS;
      }

      // Transisi FSM berbasis SoC
      switch (currentState) {
        case STATE_0_NORMAL:
          if (dataSistem.persentaseSoC < SOC_SIAGA)
            currentState = STATE_1_SIAGA;
          break;

        case STATE_1_SIAGA:
          if (dataSistem.persentaseSoC < SOC_KRITIS)
            currentState = STATE_2_KRITIS;
          else if (dataSistem.persentaseSoC >= (SOC_SIAGA + HISTERESIS_NORMAL)
                   && dataSistem.dayaAC < AMBANG_OVERLOAD)
            currentState = STATE_0_NORMAL;
          break;

        case STATE_2_KRITIS:
          if (dataSistem.persentaseSoC < SOC_DARURAT)
            currentState = STATE_3_DARURAT;
          else if (dataSistem.persentaseSoC >= (SOC_KRITIS + HISTERESIS_SIAGA)
                   && dataSistem.dayaAC < AMBANG_OVERLOAD)
            currentState = STATE_1_SIAGA;
          break;

        case STATE_3_DARURAT:
          if (dataSistem.persentaseSoC >= (SOC_DARURAT + HISTERESIS_KRITIS)
              && dataSistem.dayaAC < AMBANG_OVERLOAD)
            currentState = STATE_2_KRITIS;
          break;
      }

      dataSistem.stateFSM = currentState;
      stateUntukAktuator  = currentState;
      xSemaphoreGive(xMutexData);

    } else {
      stateUntukAktuator = currentState;
    }

    switch (stateUntukAktuator) {
      case STATE_0_NORMAL:  eksekusiAktuator(true,  true,  true,  true);  break;
      case STATE_1_SIAGA:   eksekusiAktuator(true,  true,  false, true);  break;
      case STATE_2_KRITIS:  eksekusiAktuator(true,  false, false, true);  break;
      case STATE_3_DARURAT: eksekusiAktuator(false, false, false, false); break;
    }

    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}

// ==========================================
// CORE 0 — TELEMETRY & BLYNK (tiap 10ms Blynk.run, tiap 1 detik kirim data)
// ==========================================
void vTaskIoTCloud(void *pvParameters) {
  TelemetriData     salinan;
  unsigned long     waktuTerakhirTelemetri = 0;
  unsigned long     waktuTerakhirReconnect = 0;

  // Jeda 2 detik sebelum koneksi pertama ke Blynk.
  // Tanpa jeda ini, Blynk.connect() bersaing dengan inisialisasi
  // RTOS scheduler yang baru saja selesai membuat kedua task.
  vTaskDelay(pdMS_TO_TICKS(2000));

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("[Blynk] Memulai koneksi ke blynk.cloud...");
    Blynk.connect(5000);
  }

  for (;;) {
    unsigned long sekarang = millis();

    // --- AUTO-RECONNECT WIFI jika putus ---
    // Diperlukan karena jika WiFi putus, Blynk tidak bisa reconnect sendiri.
    // Cek hanya tiap INTERVAL_RECONNECT agar tidak spam WiFi.begin().
    if (WiFi.status() != WL_CONNECTED) {
      if (sekarang - waktuTerakhirReconnect >= INTERVAL_RECONNECT) {
        waktuTerakhirReconnect = sekarang;
        Serial.println("[WiFi] Koneksi putus, reconnecting...");
        WiFi.disconnect(false); // false = jangan hapus credentials
        WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
        // Tunggu maksimal 5 detik untuk WiFi reconnect
        unsigned long t = millis();
        while (WiFi.status() != WL_CONNECTED && millis() - t < 5000) {
          vTaskDelay(pdMS_TO_TICKS(200));
        }
        if (WiFi.status() == WL_CONNECTED) {
          Serial.println("[WiFi] Reconnected.");
        }
      }
      // WiFi belum konek, skip Blynk.run() dan telemetri
      vTaskDelay(pdMS_TO_TICKS(INTERVAL_BLYNK_RUN));
      continue;
    }

    // --- BLYNK.RUN() dipanggil SELALU saat WiFi tersedia ---
    // Menangani handshake, keepalive, dan proses reconnect internal Blynk.
    Blynk.run();

    // --- RECONNECT BLYNK jika WiFi OK tapi Blynk putus ---
    if (!Blynk.connected()) {
      if (sekarang - waktuTerakhirReconnect >= INTERVAL_RECONNECT) {
        waktuTerakhirReconnect = sekarang;
        Serial.println("[Blynk] Reconnecting ke blynk.cloud...");
        Blynk.connect(2000);
      }
    }

    // --- TELEMETRI: kirim data tiap 1 detik ---
    if (sekarang - waktuTerakhirTelemetri >= INTERVAL_TELEMETRI) {
      waktuTerakhirTelemetri = sekarang;

      if (xSemaphoreTake(xMutexData, pdMS_TO_TICKS(50)) == pdTRUE) {
        salinan = dataSistem;
        xSemaphoreGive(xMutexData);

        // Serial log
        Serial.println("==================================================");
        Serial.printf("[DC]  V Baterai: %.2f V | SoC: %.1f %%\n",
                      salinan.teganganDC, salinan.persentaseSoC);
        Serial.printf("[AC]  V: %.1f V | I: %.3f A | P: %.1f W | PF: %.2f | E: %.3f kWh | Sensor: %s\n",
                      salinan.teganganAC, salinan.arusAC, salinan.dayaAC,
                      salinan.faktorDaya, salinan.energiAC,
                      salinan.sensorPZEMValid ? "OK" : "TIDAK");
        Serial.printf("[SYS] State: %d (%s) | WiFi: %s | Blynk: %s\n",
                      salinan.stateFSM,
                      labelState((StateSistem)salinan.stateFSM),
                      WiFi.status() == WL_CONNECTED ? "OK" : "Putus",
                      Blynk.connected() ? "OK" : "Putus");

        // Kirim ke Blynk
        if (Blynk.connected()) {
          Blynk.virtualWrite(VPIN_TEGANGAN_DC, salinan.teganganDC);
          Blynk.virtualWrite(VPIN_SOC,         salinan.persentaseSoC);
          Blynk.virtualWrite(VPIN_TEGANGAN_AC, salinan.teganganAC);
          Blynk.virtualWrite(VPIN_ARUS_AC,     salinan.arusAC);
          Blynk.virtualWrite(VPIN_DAYA_AC,     salinan.dayaAC);
          Blynk.virtualWrite(VPIN_FAKTOR_DAYA, salinan.faktorDaya);
          Blynk.virtualWrite(VPIN_ENERGI_AC,   salinan.energiAC);
          Blynk.virtualWrite(VPIN_STATE_FSM,   salinan.stateFSM);
          Blynk.virtualWrite(VPIN_LABEL_STATE, labelState((StateSistem)salinan.stateFSM));
        }
      }
    }

    // Delay pendek agar Blynk.run() sering dipanggil (keepalive ~setiap 10ms)
    // tanpa memblokir task lain di Core 0.
    vTaskDelay(pdMS_TO_TICKS(INTERVAL_BLYNK_RUN));
  }
}

// ==========================================
// SENSOR DRIVER
// ==========================================
void bacaSensorAktual() {
  // INA219: hanya Bus Voltage, tanpa shunt/arus
  // (VIN+ ke (+) baterai, VIN- ke GND — tidak disisipkan di jalur arus beban)
  float teganganDC_baru = ina219.getBusVoltage_V();

  // ---------------------------------------------------------------
  // KALIBRASI SoC: LOOKUP TABLE + INTERPOLASI LINEAR
  // ---------------------------------------------------------------
  // Sumber data: pengukuran OCV (Open Circuit Voltage) baterai aktual.
  // Batas bawah dikoreksi ke 11.80V (bukan 10.00V dari data asli)
  // karena 10.00V adalah deep-discharge yang merusak sel timbal-asam.
  // Pada sistem ini, STATE_3_DARURAT (SoC<15%) sudah memutus beban
  // jauh sebelum tegangan menyentuh batas berbahaya.
  //
  // Titik kalibrasi (tegangan OCV -> SoC):
  //  0%  = 11.80V  (koreksi dari 10.00V — batas aman discharge)
  // 10%  = 12.00V
  // 20%  = 12.80V
  // 30%  = 12.88V
  // 40%  = 13.00V
  // 50%  = 13.04V
  // 60%  = 13.08V
  // 70%  = 13.20V
  // 80%  = 13.28V
  // 90%  = 13.40V
  // 100% = 13.60V  (resting/calm — bukan 14.6V charging voltage)
  // CATATAN: 14.6V adalah tegangan saat charging aktif (absorb phase),
  // bukan OCV. Lookup table menggunakan tegangan resting (calm).

  // Tabel disimpan di PROGMEM agar tidak memakan RAM dinamis
  static const float OCV_TABLE[] PROGMEM = {
    11.80f, 12.00f, 12.80f, 12.88f, 13.00f,
    13.04f, 13.08f, 13.20f, 13.28f, 13.40f, 13.60f
  };
  // SoC yang bersesuaian (0, 10, 20, ... 100%)
  static const float SOC_TABLE[] PROGMEM = {
    0.0f, 10.0f, 20.0f, 30.0f, 40.0f,
    50.0f, 60.0f, 70.0f, 80.0f, 90.0f, 100.0f
  };
  const int N_TITIK = 11;

  float socMentah = 0.0f;

  if (teganganDC_baru <= pgm_read_float(&OCV_TABLE[0])) {
    // Di bawah batas aman minimum -> 0%
    socMentah = 0.0f;
  } else if (teganganDC_baru >= pgm_read_float(&OCV_TABLE[N_TITIK - 1])) {
    // Di atas batas penuh resting -> 100%
    socMentah = 100.0f;
  } else {
    // Cari segmen yang sesuai lalu interpolasi linear
    for (int i = 0; i < N_TITIK - 1; i++) {
      float v_bawah = pgm_read_float(&OCV_TABLE[i]);
      float v_atas  = pgm_read_float(&OCV_TABLE[i + 1]);
      if (teganganDC_baru >= v_bawah && teganganDC_baru < v_atas) {
        float soc_bawah = pgm_read_float(&SOC_TABLE[i]);
        float soc_atas  = pgm_read_float(&SOC_TABLE[i + 1]);
        // Interpolasi: proporsi posisi tegangan dalam segmen
        socMentah = soc_bawah + (soc_atas - soc_bawah)
                    * ((teganganDC_baru - v_bawah) / (v_atas - v_bawah));
        break;
      }
    }
  }
  socMentah = constrain(socMentah, 0.0f, 100.0f);

  // PZEM-004T: tegangan, arus, daya aktif, faktor daya, energi kumulatif
  float pzemVoltage = pzem.voltage();
  float pzemCurrent = pzem.current();
  float pzemPower   = pzem.power();
  float pzemPF      = pzem.pf();
  float pzemEnergy  = pzem.energy();

  bool pzemValid = (!isnan(pzemVoltage) && !isnan(pzemCurrent) &&
                    !isnan(pzemPower)   && !isnan(pzemPF)      &&
                    !isnan(pzemEnergy));

  if (xSemaphoreTake(xMutexData, pdMS_TO_TICKS(10)) == pdTRUE) {
    dataSistem.teganganDC    = teganganDC_baru;
    dataSistem.persentaseSoC = (ALPHA_FILTER_SOC * socMentah)
                             + ((1.0f - ALPHA_FILTER_SOC) * dataSistem.persentaseSoC);
    dataSistem.sensorPZEMValid = pzemValid;

    if (pzemValid) {
      dataSistem.teganganAC = pzemVoltage;
      dataSistem.arusAC     = pzemCurrent;
      dataSistem.dayaAC     = pzemPower;
      dataSistem.faktorDaya = pzemPF;
      dataSistem.energiAC   = pzemEnergy;
    }
    xSemaphoreGive(xMutexData);
  }
}

// ==========================================
// AKTUATOR DRIVER
// ==========================================
void eksekusiAktuator(bool a, bool b, bool c, bool d) {
  digitalWrite(PIN_SAKELAR_A, a ? LOW : HIGH);
  digitalWrite(PIN_SAKELAR_B, b ? LOW : HIGH);
  digitalWrite(PIN_SAKELAR_C, c ? LOW : HIGH);
  digitalWrite(PIN_SAKELAR_D, d ? LOW : HIGH);
}

// ==========================================
// HELPER — LABEL STATE FSM
// ==========================================
const char* labelState(StateSistem s) {
  switch (s) {
    case STATE_0_NORMAL:  return "NORMAL";
    case STATE_1_SIAGA:   return "SIAGA";
    case STATE_2_KRITIS:  return "KRITIS";
    case STATE_3_DARURAT: return "DARURAT";
    default:              return "UNKNOWN";
  }
}
