/*
 * ============================================================================
 * SISTEM KLASIFIKASI WARNA BENDA BERBASIS AI (KNN) MENGGUNAKAN ESP32-S3 & FreeRTOS
 * Kelompok 12 - S1 Teknik Elektro, Universitas Telkom
 * (File tunggal — bisa langsung dibuka atau di-copy-paste ke Arduino IDE)
 *
 * Perangkat Keras (sesuai Tabel 3.2 Laporan):
 * - Board          : ESP32-S3
 * - Sensor Warna   : TCS34725 (I2C -> SDA = GPIO 8, SCL = GPIO 9, VCC = 3V3)
 * - Indikator      : LED RGB 4 Kaki Common Cathode + Resistor 220 Ohm
 *                    (R = GPIO 4, G = GPIO 5, B = GPIO 6, Common = GND)
 *
 * Arsitektur FreeRTOS (5 Task + Queue + Pengukuran Deadline):
 * 1. SensorTask        (Period 100 ms, Deadline 80 ms)  -> Baca TCS34725
 * 2. PreprocessingTask (Event Queue,  Deadline 20 ms)  -> Normalisasi fitur RGBC
 * 3. KNNTask           (Event Queue,  Deadline 30 ms)  -> Klasifikasi KNN 9 warna
 * 4. LEDOutputTask     (Event Queue,  Deadline 10 ms)  -> Kendali PWM LED RGB
 * 5. SystemMonitorTask (Period 1000 ms, Deadline 100 ms)-> Monitor, Timing, Kalibrasi
 * ============================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_TCS34725.h>
#include <Preferences.h>
#include <math.h>

// ---------------------- KONFIGURASI PIN ESP32-S3 ----------------------------
#define PIN_I2C_SDA   8
#define PIN_I2C_SCL   9

#define PIN_LED_R     4
#define PIN_LED_G     5
#define PIN_LED_B     6

#define PWM_FREQ_HZ   5000
#define PWM_RES_BITS  8

// ---------------------- KONFIGURASI PERIODE & DEADLINE ----------------------
#define PERIOD_SENSOR_MS    100
#define PERIOD_MONITOR_MS   1000

#define DEADLINE_SENSOR_US  80000UL   // 80 ms
#define DEADLINE_PRE_US     20000UL   // 20 ms
#define DEADLINE_KNN_US     30000UL   // 30 ms
#define DEADLINE_LED_US     10000UL   // 10 ms
#define DEADLINE_MON_US     100000UL  // 100 ms

// ============================================================================
// KONFIGURASI 9 KELAS WARNA & MODEL KNN
// 5 warna awal : Merah, Hijau, Biru, Orange, Pink
// 4 warna baru : Kuning, Ungu, Putih, Hitam
// ============================================================================
#define NUM_CLASSES         9
#define NUM_FEATURES        4         // [r_norm, g_norm, b_norm, c_norm]
#define MAX_SAMPLES         180       // Maksimal 20 sampel x 9 warna
#define KNN_K               3         // Jumlah tetangga terdekat (ganjil: 3 atau 5)

// Ambang batas deteksi objek & penolakan kelas (rejection threshold)
#define MIN_CLEAR_RAW       60        // Jika C < 60, dianggap terlalu gelap / tidak ada benda
#define CLEAR_REF_MAX       12000.0f  // Nilai referensi Clear untuk normalisasi kecerahan (0..1)
#define BRIGHTNESS_WEIGHT   0.75f     // Bobot fitur kecerahan agar Putih/Hitam terpisah dari warna lain
#define MAX_KNN_DISTANCE    0.38f     // Jika jarak terdekat > nilai ini -> Tidak Dikenal

enum ColorId : int8_t {
  COLOR_UNKNOWN = -1,
  COLOR_MERAH   = 0,
  COLOR_HIJAU   = 1,
  COLOR_BIRU    = 2,
  COLOR_ORANGE  = 3,
  COLOR_PINK    = 4,
  COLOR_KUNING  = 5,
  COLOR_UNGU    = 6,
  COLOR_PUTIH   = 7,
  COLOR_HITAM   = 8
};

struct ColorInfo {
  const char* name;
  uint8_t ledR;
  uint8_t ledG;
  uint8_t ledB;
};

// Pemetaan nama kelas -> warna PWM pada LED RGB Common Cathode (0..255)
static const ColorInfo COLOR_TABLE[NUM_CLASSES] = {
  {"Merah",  255,   0,   0}, // 0
  {"Hijau",    0, 255,   0}, // 1
  {"Biru",     0,   0, 255}, // 2
  {"Orange", 255,  70,   0}, // 3
  {"Pink",   255,  30, 120}, // 4
  {"Kuning", 255, 210,   0}, // 5
  {"Ungu",   150,   0, 255}, // 6
  {"Putih",  255, 255, 255}, // 7
  {"Hitam",   15,  15,  15}  // 8 (Redup sangat pelan karena LED tidak bisa memancarkan warna gelap)
};

struct ColorSample {
  float f[NUM_FEATURES]; // [r/(R+G+B), g/(R+G+B), b/(R+G+B), c_norm]
  int8_t label;
};
 
// Dataset bawaan awal (9 warna x 3 sampel).
// Sangat disarankan kalibrasi langsung via Serial Monitor ("clear" lalu "cal 0".."cal 8")
// agar sesuai dengan pencahayaan & benda fisik yang digunakan.
static const ColorSample DEFAULT_DATASET[] = {
  // 0: Merah (R dominan)
  {{0.68f, 0.17f, 0.15f, 0.25f}, COLOR_MERAH},
  {{0.64f, 0.19f, 0.17f, 0.28f}, COLOR_MERAH},
  {{0.71f, 0.15f, 0.14f, 0.22f}, COLOR_MERAH},

  // 1: Hijau (G dominan)
  {{0.22f, 0.56f, 0.22f, 0.30f}, COLOR_HIJAU},
  {{0.20f, 0.59f, 0.21f, 0.28f}, COLOR_HIJAU},
  {{0.24f, 0.53f, 0.23f, 0.33f}, COLOR_HIJAU},

  // 2: Biru (B dominan)
  {{0.16f, 0.26f, 0.58f, 0.26f}, COLOR_BIRU},
  {{0.15f, 0.24f, 0.61f, 0.24f}, COLOR_BIRU},
  {{0.18f, 0.27f, 0.55f, 0.29f}, COLOR_BIRU},

  // 3: Orange (R tinggi, G sedang, B rendah)
  {{0.57f, 0.31f, 0.12f, 0.42f}, COLOR_ORANGE},
  {{0.55f, 0.33f, 0.12f, 0.45f}, COLOR_ORANGE},
  {{0.59f, 0.29f, 0.12f, 0.40f}, COLOR_ORANGE},

  // 4: Pink (R tinggi, B sedang-tinggi, G agak rendah, cukup terang)
  {{0.49f, 0.22f, 0.29f, 0.52f}, COLOR_PINK},
  {{0.47f, 0.23f, 0.30f, 0.55f}, COLOR_PINK},
  {{0.51f, 0.21f, 0.28f, 0.49f}, COLOR_PINK},

  // 5: Kuning (R dan G sama-sama tinggi, B sangat rendah, terang)
  {{0.45f, 0.43f, 0.12f, 0.65f}, COLOR_KUNING},
  {{0.44f, 0.44f, 0.12f, 0.68f}, COLOR_KUNING},
  {{0.46f, 0.42f, 0.12f, 0.62f}, COLOR_KUNING},

  // 6: Ungu (R dan B sedang-tinggi, G rendah, agak gelap)
  {{0.39f, 0.19f, 0.42f, 0.22f}, COLOR_UNGU},
  {{0.37f, 0.20f, 0.43f, 0.24f}, COLOR_UNGU},
  {{0.41f, 0.18f, 0.41f, 0.20f}, COLOR_UNGU},

  // 7: Putih (R, G, B seimbang dan Clear sangat tinggi)
  {{0.34f, 0.34f, 0.32f, 0.88f}, COLOR_PUTIH},
  {{0.33f, 0.34f, 0.33f, 0.92f}, COLOR_PUTIH},
  {{0.35f, 0.33f, 0.32f, 0.84f}, COLOR_PUTIH},

  // 8: Hitam (R, G, B relatif seimbang namun Clear sangat rendah)
  {{0.35f, 0.33f, 0.32f, 0.06f}, COLOR_HITAM},
  {{0.34f, 0.34f, 0.32f, 0.08f}, COLOR_HITAM},
  {{0.36f, 0.32f, 0.32f, 0.05f}, COLOR_HITAM}
};

static const uint16_t DEFAULT_DATASET_COUNT = sizeof(DEFAULT_DATASET) / sizeof(DEFAULT_DATASET[0]);

// ---------------------- OBJEK GLOBAL & RTOS HANDLES -------------------------
// Integration time 24 ms dipilih agar total waktu baca sensor (~25-28 ms)
// selalu aman di bawah deadline SensorTask (80 ms).
Adafruit_TCS34725 tcs = Adafruit_TCS34725(TCS34725_INTEGRATIONTIME_24MS, TCS34725_GAIN_4X);
Preferences prefs;

QueueHandle_t queueSensorToPre = NULL;
QueueHandle_t queuePreToKNN    = NULL;
QueueHandle_t queueKNNToLED    = NULL;

SemaphoreHandle_t mutexDataset = NULL;
portMUX_TYPE statsMux          = portMUX_INITIALIZER_UNLOCKED;

// ---------------------- STRUKTUR DATA ANTAR-TASK ----------------------------
struct RawSensorData {
  uint16_t r;
  uint16_t g;
  uint16_t b;
  uint16_t c;
  bool sensorOk;
  uint32_t seqId;
};

struct PreprocessedData {
  float features[NUM_FEATURES]; // [r_norm, g_norm, b_norm, c_norm]
  bool validObject;
  uint16_t rawR, rawG, rawB, rawC;
  uint32_t seqId;
};

struct ClassificationResult {
  int8_t predictedClass; // ColorId (-1 jika tidak dikenal)
  float minDistance;
  float confidence;      // Proporsi vote tetangga (0.0 .. 1.0)
  bool validObject;
  uint16_t rawR, rawG, rawB, rawC;
  uint32_t seqId;
};

struct TaskTimingStats {
  uint32_t minUs;
  uint32_t maxUs;
  uint64_t sumUs;
  uint32_t count;
  uint32_t missCount;
  uint32_t deadlineUs;
};

// Indeks statistik: 0=Sensor, 1=Preprocess, 2=KNN, 3=LED, 4=Monitor
enum StatIdx { STAT_SENSOR = 0, STAT_PRE = 1, STAT_KNN = 2, STAT_LED = 3, STAT_MON = 4 };
static TaskTimingStats taskStats[5];
static const char* TASK_NAMES[5] = {
  "Sensor Task",
  "Preprocessing Task",
  "KNN Classification Task",
  "LED Output Task",
  "System Monitor Task"
};

// Dataset aktif di RAM (diisi dari Flash NVS atau DEFAULT_DATASET)
static ColorSample activeDataset[MAX_SAMPLES];
static uint16_t activeDatasetCount = 0;

// Snapshot hasil terbaru untuk ditampilkan SystemMonitorTask
static volatile bool gSensorConnected = false;
static ClassificationResult gLatestResult = {COLOR_UNKNOWN, 99.0f, 0.0f, false, 0, 0, 0, 0, 0};
static PreprocessedData gLatestFeatures = {{0, 0, 0, 0}, false, 0, 0, 0, 0, 0};
static TaskHandle_t hTaskHandles[5] = {NULL};

// ============================================================================
// HELPER: PWM LED RGB (Kompatibel ESP32 Arduino Core 2.x dan 3.x)
// ============================================================================
void setupLedPwm() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcAttach(PIN_LED_R, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcAttach(PIN_LED_G, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcAttach(PIN_LED_B, PWM_FREQ_HZ, PWM_RES_BITS);
#else
  ledcSetup(0, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcSetup(1, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcSetup(2, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcAttachPin(PIN_LED_R, 0);
  ledcAttachPin(PIN_LED_G, 1);
  ledcAttachPin(PIN_LED_B, 2);
#endif
}

void writeLedRgb(uint8_t r, uint8_t g, uint8_t b) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcWrite(PIN_LED_R, r);
  ledcWrite(PIN_LED_G, g);
  ledcWrite(PIN_LED_B, b);
#else
  ledcWrite(0, r);
  ledcWrite(1, g);
  ledcWrite(2, b);
#endif
}

// ============================================================================
// HELPER: STATISTIK PENGUKURAN WAKTU EKSEKUSI & DEADLINE
// ============================================================================
void initAllStats() {
  uint32_t deadlines[5] = {
    DEADLINE_SENSOR_US, DEADLINE_PRE_US, DEADLINE_KNN_US, DEADLINE_LED_US, DEADLINE_MON_US
  };
  portENTER_CRITICAL(&statsMux);
  for (int i = 0; i < 5; i++) {
    taskStats[i].minUs = UINT32_MAX;
    taskStats[i].maxUs = 0;
    taskStats[i].sumUs = 0;
    taskStats[i].count = 0;
    taskStats[i].missCount = 0;
    taskStats[i].deadlineUs = deadlines[i];
  }
  portEXIT_CRITICAL(&statsMux);
}

void recordTaskDuration(StatIdx idx, uint32_t durationUs) {
  portENTER_CRITICAL(&statsMux);
  TaskTimingStats& s = taskStats[idx];
  if (durationUs < s.minUs) s.minUs = durationUs;
  if (durationUs > s.maxUs) s.maxUs = durationUs;
  s.sumUs += durationUs;
  s.count++;
  if (durationUs > s.deadlineUs) {
    s.missCount++;
  }
  portEXIT_CRITICAL(&statsMux);
}

// ============================================================================
// HELPER: MANAJEMEN DATASET (LOAD / SAVE KE NVS FLASH)
// ============================================================================
void loadDefaultDataset() {
  xSemaphoreTake(mutexDataset, portMAX_DELAY);
  activeDatasetCount = min((uint16_t)MAX_SAMPLES, DEFAULT_DATASET_COUNT);
  for (uint16_t i = 0; i < activeDatasetCount; i++) {
    activeDataset[i] = DEFAULT_DATASET[i];
  }
  xSemaphoreGive(mutexDataset);
}

void saveDatasetToNVS() {
  prefs.begin("knn_color", false);
  xSemaphoreTake(mutexDataset, portMAX_DELAY);
  prefs.putUShort("count", activeDatasetCount);
  prefs.putBytes("samples", activeDataset, activeDatasetCount * sizeof(ColorSample));
  xSemaphoreGive(mutexDataset);
  prefs.end();
}

bool loadDatasetFromNVS() {
  prefs.begin("knn_color", true);
  uint16_t cnt = prefs.getUShort("count", 0);
  if (cnt == 0 || cnt > MAX_SAMPLES) {
    prefs.end();
    return false;
  }
  size_t expectedBytes = cnt * sizeof(ColorSample);
  size_t storedBytes = prefs.getBytesLength("samples");
  if (storedBytes != expectedBytes) {
    prefs.end();
    return false;
  }
  xSemaphoreTake(mutexDataset, portMAX_DELAY);
  prefs.getBytes("samples", activeDataset, expectedBytes);
  activeDatasetCount = cnt;
  xSemaphoreGive(mutexDataset);
  prefs.end();
  return true;
}

// ============================================================================
// HELPER: PRAPEMROSESAN & ALGORITMA KNN
// ============================================================================
void extractFeatures(uint16_t r, uint16_t g, uint16_t b, uint16_t c, float out[NUM_FEATURES]) {
  float sum = (float)r + (float)g + (float)b;
  if (sum < 1.0f) sum = 1.0f;

  out[0] = (float)r / sum;
  out[1] = (float)g / sum;
  out[2] = (float)b / sum;

  float cNorm = (float)c / CLEAR_REF_MAX;
  if (cNorm > 1.0f) cNorm = 1.0f;
  if (cNorm < 0.0f) cNorm = 0.0f;
  out[3] = cNorm;
}

float computeEuclideanDistance(const float a[NUM_FEATURES], const float b[NUM_FEATURES]) {
  float sumSq = 0.0f;
  for (int i = 0; i < 3; i++) {
    float d = a[i] - b[i];
    sumSq += d * d;
  }
  float dc = (a[3] - b[3]) * BRIGHTNESS_WEIGHT;
  sumSq += dc * dc;
  return sqrtf(sumSq);
}

void classifyKNN(const float features[NUM_FEATURES], int8_t& outClass, float& outMinDist, float& outConf) {
  struct Neighbor {
    float dist;
    int8_t label;
  };

  // Simpan K tetangga terdekat tanpa mengurutkan seluruh array (O(N * K))
  Neighbor topK[KNN_K];
  for (int k = 0; k < KNN_K; k++) {
    topK[k].dist = 1e9f;
    topK[k].label = COLOR_UNKNOWN;
  }

  xSemaphoreTake(mutexDataset, portMAX_DELAY);
  uint16_t n = activeDatasetCount;
  for (uint16_t i = 0; i < n; i++) {
    float d = computeEuclideanDistance(features, activeDataset[i].f);
    if (d < topK[KNN_K - 1].dist) {
      topK[KNN_K - 1].dist = d;
      topK[KNN_K - 1].label = activeDataset[i].label;
      // Insertion sort kecil pada array ukuran K
      for (int j = KNN_K - 1; j > 0 && topK[j].dist < topK[j - 1].dist; j--) {
        Neighbor tmp = topK[j];
        topK[j] = topK[j - 1];
        topK[j - 1] = tmp;
      }
    }
  }
  xSemaphoreGive(mutexDataset);

  outMinDist = topK[0].dist;
  if (n == 0 || outMinDist > MAX_KNN_DISTANCE) {
    outClass = COLOR_UNKNOWN;
    outConf = 0.0f;
    return;
  }

  // Majority voting dari K tetangga terdekat
  uint8_t votes[NUM_CLASSES] = {0};
  for (int k = 0; k < KNN_K; k++) {
    if (topK[k].label >= 0 && topK[k].label < NUM_CLASSES) {
      votes[topK[k].label]++;
    }
  }

  int8_t bestLabel = topK[0].label; // Tie-breaker: tetangga paling dekat
  uint8_t bestVotes = 0;
  for (int c = 0; c < NUM_CLASSES; c++) {
    if (votes[c] > bestVotes) {
      bestVotes = votes[c];
      bestLabel = (int8_t)c;
    } else if (votes[c] == bestVotes && bestVotes > 0) {
      // Jika seri, pilih label yang muncul paling dekat (urutan topK[0..K-1])
      for (int k = 0; k < KNN_K; k++) {
        if (topK[k].label == bestLabel) break;
        if (topK[k].label == c) {
          bestLabel = (int8_t)c;
          break;
        }
      }
    }
  }

  outClass = bestLabel;
  outConf = (float)bestVotes / (float)KNN_K;
}

// ============================================================================
// TASK 1: SENSOR TASK (Periode 100 ms, Deadline 80 ms)
// ============================================================================
void SensorTask(void* pvParameters) {
  TickType_t lastWake = xTaskGetTickCount();
  uint32_t seq = 0;

  for (;;) {
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(PERIOD_SENSOR_MS));
    uint32_t t0 = micros();

    RawSensorData pkt;
    pkt.seqId = ++seq;
    pkt.r = pkt.g = pkt.b = pkt.c = 0;
    pkt.sensorOk = false;

    if (gSensorConnected) {
      tcs.getRawData(&pkt.r, &pkt.g, &pkt.b, &pkt.c);
      // Cek I2C sederhana: jika semua 0xFFFF berarti error bus I2C
      if (!(pkt.r == 0xFFFF && pkt.g == 0xFFFF && pkt.b == 0xFFFF && pkt.c == 0xFFFF)) {
        pkt.sensorOk = true;
      } else {
        Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
        Wire.setClock(400000);
        gSensorConnected = tcs.begin(TCS34725_ADDRESS, &Wire);
      }
    } else {
      // Coba inisialisasi ulang jika sensor sempat terlepas
      Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
      Wire.setClock(400000);
      gSensorConnected = tcs.begin(TCS34725_ADDRESS, &Wire);
    }

    xQueueOverwrite(queueSensorToPre, &pkt);
    recordTaskDuration(STAT_SENSOR, micros() - t0);
  }
}

// ============================================================================
// TASK 2: PREPROCESSING TASK (Event-driven Queue, Deadline 20 ms)
// ============================================================================
void PreprocessingTask(void* pvParameters) {
  RawSensorData raw;

  for (;;) {
    if (xQueueReceive(queueSensorToPre, &raw, portMAX_DELAY) == pdTRUE) {
      uint32_t t0 = micros();

      PreprocessedData pre;
      pre.seqId = raw.seqId;
      pre.rawR = raw.r;
      pre.rawG = raw.g;
      pre.rawB = raw.b;
      pre.rawC = raw.c;

      uint32_t rgbSum = (uint32_t)raw.r + raw.g + raw.b;
      if (raw.sensorOk && raw.c >= MIN_CLEAR_RAW && rgbSum > 0) {
        pre.validObject = true;
        extractFeatures(raw.r, raw.g, raw.b, raw.c, pre.features);
      } else {
        pre.validObject = false;
        memset(pre.features, 0, sizeof(pre.features));
      }

      portENTER_CRITICAL(&statsMux);
      gLatestFeatures = pre;
      portEXIT_CRITICAL(&statsMux);

      xQueueOverwrite(queuePreToKNN, &pre);
      recordTaskDuration(STAT_PRE, micros() - t0);
    }
  }
}

// ============================================================================
// TASK 3: KNN CLASSIFICATION TASK (Event-driven Queue, Deadline 30 ms)
// ============================================================================
void KNNClassificationTask(void* pvParameters) {
  PreprocessedData pre;

  for (;;) {
    if (xQueueReceive(queuePreToKNN, &pre, portMAX_DELAY) == pdTRUE) {
      uint32_t t0 = micros();

      ClassificationResult res;
      res.seqId = pre.seqId;
      res.rawR = pre.rawR;
      res.rawG = pre.rawG;
      res.rawB = pre.rawB;
      res.rawC = pre.rawC;
      res.validObject = pre.validObject;

      if (pre.validObject) {
        classifyKNN(pre.features, res.predictedClass, res.minDistance, res.confidence);
      } else {
        res.predictedClass = COLOR_UNKNOWN;
        res.minDistance = 99.0f;
        res.confidence = 0.0f;
      }

      portENTER_CRITICAL(&statsMux);
      gLatestResult = res;
      portEXIT_CRITICAL(&statsMux);

      xQueueOverwrite(queueKNNToLED, &res);
      recordTaskDuration(STAT_KNN, micros() - t0);
    }
  }
}

// ============================================================================
// TASK 4: LED OUTPUT TASK (Event-driven Queue, Deadline 10 ms)
// ============================================================================
void LEDOutputTask(void* pvParameters) {
  ClassificationResult res;

  for (;;) {
    if (xQueueReceive(queueKNNToLED, &res, portMAX_DELAY) == pdTRUE) {
      uint32_t t0 = micros();

      if (res.validObject && res.predictedClass >= 0 && res.predictedClass < NUM_CLASSES) {
        const ColorInfo& info = COLOR_TABLE[res.predictedClass];
        writeLedRgb(info.ledR, info.ledG, info.ledB);
      } else {
        // Tidak valid / tidak ada objek / tidak dikenal -> LED mati
        writeLedRgb(0, 0, 0);
      }

      recordTaskDuration(STAT_LED, micros() - t0);
    }
  }
}

// ============================================================================
// HELPER SERIAL COMMANDS (KALIBRASI 9 WARNA, RESET, DUMP, BENCHMARK)
// ============================================================================
void printHelp() {
  Serial.println("\n=== MENU KALIBRASI & PENGUJIAN (9 WARNA KNN) ===");
  Serial.println("Daftar ID Warna:");
  for (int i = 0; i < NUM_CLASSES; i++) {
    Serial.printf("  %d = %s\n", i, COLOR_TABLE[i].name);
  }
  Serial.println("Perintah Serial:");
  Serial.println("  cal <id>   -> Rekam 5 sampel dari sensor saat ini ke kelas <id> & simpan ke Flash");
  Serial.println("  del <id>   -> Hapus semua sampel milik kelas <id> saja & simpan ke Flash");
  Serial.println("  clear      -> Kosongkan dataset kustom (siap kalibrasi ulang dari 0)");
  Serial.println("  default    -> Kembalikan ke DEFAULT_DATASET bawaan");
  Serial.println("  dump       -> Cetak seluruh dataset dalam format array C++ (untuk laporan)");
  Serial.println("  stats      -> Tampilkan tabel waktu eksekusi (min/avg/max) & stack untuk Tabel 4.5 & 5.6");
  Serial.println("  resetstats -> Reset statistik timing untuk memulai pengukuran 30 detik baru");
  Serial.println("  help       -> Tampilkan menu ini\n");
}

void printTimingReport() {
  Serial.println("\n=== LAPORAN WAKTU EKSEKUSI & DEADLINE (Tabel 4.5 & 5.6) ===");
  Serial.printf("%-24s | %-10s | %-9s | %-9s | %-9s | %-6s | %-8s\n",
                "Task", "Deadline", "Min(us)", "Avg(us)", "Max(us)", "Miss", "StackMin");
  Serial.println("------------------------------------------------------------------------------------------");
  for (int i = 0; i < 5; i++) {
    TaskTimingStats s;
    portENTER_CRITICAL(&statsMux);
    s = taskStats[i];
    portEXIT_CRITICAL(&statsMux);

    uint32_t avgUs = (s.count > 0) ? (uint32_t)(s.sumUs / s.count) : 0;
    uint32_t minUs = (s.count > 0) ? s.minUs : 0;
    UBaseType_t stackLeft = hTaskHandles[i] ? uxTaskGetStackHighWaterMark(hTaskHandles[i]) : 0;

    Serial.printf("%-24s | %6lu ms | %9lu | %9lu | %9lu | %6lu | %8lu\n",
                  TASK_NAMES[i],
                  (unsigned long)(s.deadlineUs / 1000),
                  (unsigned long)minUs,
                  (unsigned long)avgUs,
                  (unsigned long)s.maxUs,
                  (unsigned long)s.missCount,
                  (unsigned long)stackLeft);
  }
  Serial.println("==========================================================================================\n");
}

void handleSerialCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;

  if (cmd.equalsIgnoreCase("help")) {
    printHelp();
  } else if (cmd.equalsIgnoreCase("stats")) {
    printTimingReport();
  } else if (cmd.equalsIgnoreCase("resetstats")) {
    initAllStats();
    Serial.println("[INFO] Statistik waktu di-reset. Silakan tunggu >= 30 detik lalu ketik 'stats'.");
  } else if (cmd.equalsIgnoreCase("default")) {
    loadDefaultDataset();
    saveDatasetToNVS();
    Serial.printf("[INFO] Dataset dikembalikan ke bawaan (%u sampel) dan disimpan ke Flash.\n", activeDatasetCount);
  } else if (cmd.equalsIgnoreCase("clear")) {
    xSemaphoreTake(mutexDataset, portMAX_DELAY);
    activeDatasetCount = 0;
    xSemaphoreGive(mutexDataset);
    saveDatasetToNVS();
    Serial.println("[INFO] Dataset dikosongkan. Gunakan 'cal <id>' untuk merekam sampel warna baru.");
  } else if (cmd.equalsIgnoreCase("dump")) {
    xSemaphoreTake(mutexDataset, portMAX_DELAY);
    Serial.printf("\n// Total sampel aktif: %u\n", activeDatasetCount);
    for (uint16_t i = 0; i < activeDatasetCount; i++) {
      Serial.printf("  {{%.4ff, %.4ff, %.4ff, %.4ff}, %d}, // %s\n",
                    activeDataset[i].f[0],
                    activeDataset[i].f[1],
                    activeDataset[i].f[2],
                    activeDataset[i].f[3],
                    activeDataset[i].label,
                    COLOR_TABLE[activeDataset[i].label].name);
    }
    xSemaphoreGive(mutexDataset);
    Serial.println();
  } else if (cmd.startsWith("del ")) {
    String arg = cmd.substring(4);
    arg.trim();
    if (arg.length() == 0 || !isDigit(arg[0])) {
      Serial.printf("[ERR] Format: del <id> (0..%d).\n", NUM_CLASSES - 1);
      return;
    }
    int id = arg.toInt();
    if (id < 0 || id >= NUM_CLASSES) {
      Serial.printf("[ERR] ID warna harus 0..%d.\n", NUM_CLASSES - 1);
      return;
    }
    xSemaphoreTake(mutexDataset, portMAX_DELAY);
    uint16_t newCount = 0;
    uint16_t removed = 0;
    for (uint16_t i = 0; i < activeDatasetCount; i++) {
      if (activeDataset[i].label == id) {
        removed++;
      } else {
        activeDataset[newCount++] = activeDataset[i];
      }
    }
    activeDatasetCount = newCount;
    xSemaphoreGive(mutexDataset);
    saveDatasetToNVS();
    Serial.printf("[DEL] %u sampel warna %d (%s) dihapus (Total=%u) & tersimpan di Flash.\n",
                  removed, id, COLOR_TABLE[id].name, activeDatasetCount);
  } else if (cmd.startsWith("cal ")) {
    int id = cmd.substring(4).toInt();
    if (id < 0 || id >= NUM_CLASSES) {
      Serial.printf("[ERR] ID warna harus 0..%d.\n", NUM_CLASSES - 1);
      return;
    }
    if (!gSensorConnected) {
      Serial.println("[ERR] Sensor TCS34725 tidak terdeteksi.");
      return;
    }

    Serial.printf("[CAL] Merekam 5 sampel untuk warna %d (%s)...\n", id, COLOR_TABLE[id].name);
    uint8_t added = 0;
    for (int s = 0; s < 5; s++) {
      delay(120);
      PreprocessedData snap;
      portENTER_CRITICAL(&statsMux);
      snap = gLatestFeatures;
      portEXIT_CRITICAL(&statsMux);

      if (!snap.validObject) {
        Serial.printf("  Sampel %d dilewati (C=%u terlalu rendah / objek tidak terbaca).\n", s + 1, snap.rawC);
        continue;
      }

      xSemaphoreTake(mutexDataset, portMAX_DELAY);
      if (activeDatasetCount < MAX_SAMPLES) {
        ColorSample cs;
        memcpy(cs.f, snap.features, sizeof(cs.f));
        cs.label = (int8_t)id;
        activeDataset[activeDatasetCount++] = cs;
        added++;
      }
      xSemaphoreGive(mutexDataset);
      Serial.printf("  Sampel %d: R=%u G=%u B=%u C=%u -> f=[%.3f, %.3f, %.3f, %.3f]\n",
                    s + 1, snap.rawR, snap.rawG, snap.rawB, snap.rawC,
                    snap.features[0], snap.features[1], snap.features[2], snap.features[3]);
    }
    saveDatasetToNVS();
    Serial.printf("[CAL] Selesai. %u sampel ditambahkan (Total=%u) & tersimpan di Flash.\n",
                  added, activeDatasetCount);
  } else {
    Serial.printf("[ERR] Perintah tidak dikenal: '%s'. Ketik 'help' untuk daftar perintah.\n", cmd.c_str());
  }
}

// ============================================================================
// TASK 5: SYSTEM MONITOR TASK (Periode 1000 ms, Deadline 100 ms)
// ============================================================================
void SystemMonitorTask(void* pvParameters) {
  TickType_t lastWake = xTaskGetTickCount();
  uint32_t reportCount = 0;

  for (;;) {
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(PERIOD_MONITOR_MS));
    uint32_t t0 = micros();

    // Proses input perintah Serial jika ada
    bool ranSerialCmd = false;
    while (Serial.available() > 0) {
      String line = Serial.readStringUntil('\n');
      line.trim();
      if (line.length() > 0) {
        ranSerialCmd = true;
        handleSerialCommand(line);
      }
    }

    ClassificationResult snap;
    portENTER_CRITICAL(&statsMux);
    snap = gLatestResult;
    portEXIT_CRITICAL(&statsMux);

    const char* labelStr = "Tidak Dikenal / Tidak Ada Objek";
    if (snap.validObject && snap.predictedClass >= 0 && snap.predictedClass < NUM_CLASSES) {
      labelStr = COLOR_TABLE[snap.predictedClass].name;
    }

    Serial.printf("[MON #%lu] Sensor=%s | RGBC=(%u,%u,%u,%u) | Prediksi=%-10s | Dist=%.3f | Conf=%.0f%% | Samples=%u\n",
                  (unsigned long)(++reportCount),
                  gSensorConnected ? "OK" : "ERR",
                  snap.rawR, snap.rawG, snap.rawB, snap.rawC,
                  labelStr,
                  snap.minDistance,
                  snap.confidence * 100.0f,
                  activeDatasetCount);

    // Tiap 30 detik otomatis cetak ringkasan timing untuk bukti deadline
    if (reportCount % 30 == 0) {
      printTimingReport();
    }

    if (!ranSerialCmd) {
      recordTaskDuration(STAT_MON, micros() - t0);
    }
  }
}

// ============================================================================
// SETUP & LOOP
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(800);
  Serial.println("\n============================================================");
  Serial.println("SISTEM KLASIFIKASI WARNA 9 KELAS (KNN + ESP32-S3 + FreeRTOS)");
  Serial.println("============================================================");

  // 1. Inisialisasi PWM LED RGB Common Cathode
  setupLedPwm();
  writeLedRgb(0, 0, 0);

  // 2. Inisialisasi I2C (SDA=8, SCL=9) & Sensor TCS34725
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(400000);
  gSensorConnected = tcs.begin(TCS34725_ADDRESS, &Wire);
  if (gSensorConnected) {
    Serial.println("[INIT] Sensor TCS34725 terdeteksi pada I2C (GPIO 8/9).");
  } else {
    Serial.println("[WARN] TCS34725 tidak terdeteksi! Periksa kabel SDA(8), SCL(9), 3V3, GND.");
  }

  // 3. Inisialisasi RTOS Queue, Mutex, dan Statistik
  mutexDataset     = xSemaphoreCreateMutex();
  queueSensorToPre = xQueueCreate(1, sizeof(RawSensorData));
  queuePreToKNN    = xQueueCreate(1, sizeof(PreprocessedData));
  queueKNNToLED    = xQueueCreate(1, sizeof(ClassificationResult));
  initAllStats();

  // 4. Muat Dataset dari NVS Flash (jika kosong, pakai DEFAULT_DATASET)
  if (loadDatasetFromNVS()) {
    Serial.printf("[INIT] Memuat %u sampel kalibrasi dari Flash NVS.\n", activeDatasetCount);
  } else {
    loadDefaultDataset();
    Serial.printf("[INIT] Memuat %u sampel bawaan (9 warna). Ketik 'help' untuk kalibrasi.\n", activeDatasetCount);
  }

  printHelp();

  // 5. Buat 5 Task FreeRTOS (Prioritas disusun berdasar deadline & ketergantungan)
  xTaskCreatePinnedToCore(SensorTask,            "SensorTask",  4096, NULL, 3, &hTaskHandles[STAT_SENSOR], 1);
  xTaskCreatePinnedToCore(PreprocessingTask,     "PreprocTask", 4096, NULL, 4, &hTaskHandles[STAT_PRE],    1);
  xTaskCreatePinnedToCore(KNNClassificationTask, "KNNTask",     4096, NULL, 4, &hTaskHandles[STAT_KNN],    1);
  xTaskCreatePinnedToCore(LEDOutputTask,         "LEDTask",     2048, NULL, 5, &hTaskHandles[STAT_LED],    1);
  xTaskCreatePinnedToCore(SystemMonitorTask,     "MonitorTask", 6144, NULL, 1, &hTaskHandles[STAT_MON],    1);
}

void loop() {
  // Tidak digunakan karena seluruh proses berjalan di dalam 5 task FreeRTOS
  vTaskDelay(portMAX_DELAY);
}
