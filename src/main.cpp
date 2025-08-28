#include <Arduino.h>
#include <BleKeyboard.h>

/*** ==== PINLER ==== ***/
#define PIN_ENC_A   27   // CLK
#define PIN_ENC_B   14   // DT
#define PIN_ENC_SW  13   // Switch (LOW = basılı)
#define PIN_BTN_NEXT 25  // Next track button
#define PIN_BTN_PREV 26  // Previous track button
#define PIN_BATTERY  34  // Battery voltage (ADC1_CH6)
#define PIN_VIBRATOR 32  // Titreşim motoru

// Yön ters gelirse 1 yap
#define ENCODER_INVERT_DIR 0

// Bir detent = 4 yarım-adım (çoğu 24'lük enkoder böyle davranır)
static const int DETENT_STEPS = 4;

/*** ==== GÜÇ TASARRUFU ==== ***/
#define SLEEP_TIMEOUT_MS 300000  // 5 dakika hareketsizlik sonrası uyku
#define CPU_FREQ_MHZ 80          // Düşük CPU frekansı (240MHz yerine 80MHz)

/*** ==== TİTREŞİM MOTORU ==== ***/
#define VIBRATION_SHORT 50       // Kısa titreşim (ms) - volume step
#define VIBRATION_MEDIUM 100     // Orta titreşim (ms) - button press
#define VIBRATION_LONG 200       // Uzun titreşim (ms) - connection

// Son aktivite zamanı (uyku modu için)
volatile uint32_t lastActivityMs = 0;

/*** ==== BLE ==== ***/
BleKeyboard bleKeyboard("Media Dial", "Fakir R&D", 100);

/*** ==== PİL VE VOLTAJ BÖLÜCÜ ==== ***/
// 3.7V LiPo için voltaj bölücü R1=100k, R2=100k (1:2 oran) - Düşük güç tüketimi
// ADC 4095 = 3.3V -> Gerçek voltaj = ADC * 3.3 / 4095 * 2
#define BATTERY_R1 100000  // Üst direnç (100k) - güç tasarrufu için
#define BATTERY_R2 100000  // Alt direnç (100k) - güç tasarrufu için
#define ADC_MAX 4095
#define ADC_VREF 3.3
#define VOLTAGE_DIVIDER_RATIO ((BATTERY_R1 + BATTERY_R2) / (float)BATTERY_R2)

// Pil yüzdesi için voltaj seviyeleri (3.7V LiPo)
#define BATTERY_MIN_VOLTAGE 3.2  // 0%
#define BATTERY_MAX_VOLTAGE 4.2  // 100%

/*** ==== QUADRATURE DURUM TABLOSU ==== ***/
// Ben Buxton tarzı 16'lık tablo: (oldAB<<2 | newAB) -> -1, 0, +1
// AB bitleri: A=bit1, B=bit0  (INPUT_PULLUP -> HIGH=1, LOW=0)
static const int8_t QD_LUT[16] = {
  0, -1, +1,  0,
  +1,  0,  0, -1,
  -1,  0,  0, +1,
   0, +1, -1,  0
};

/*** ==== ENCODER DURUM ==== ***/
volatile uint8_t  enc_lastAB = 0;   // son AB durumu (2 bit)
volatile int16_t  enc_qdSum  = 0;   // +/− yarım-adım toplamı
volatile uint32_t enc_lastUs = 0;   // basit anti-glitch

// Çok küçük aralıklardaki (gürültü) interrupt'ları kırp
static const uint32_t ENC_MIN_INTERVAL_US = 150; // 0.15 ms

void IRAM_ATTR enc_isr() {
  uint32_t now = micros();
  if (now - enc_lastUs < ENC_MIN_INTERVAL_US) return;
  enc_lastUs = now;
  
  // Aktivite zamanını güncelle
  lastActivityMs = millis();

  // Yeni AB oku
  uint8_t a = digitalRead(PIN_ENC_A);
  uint8_t b = digitalRead(PIN_ENC_B);
  uint8_t newAB = (a << 1) | b;

  // Geçişi tabloyla değerlendir
  uint8_t idx = ((enc_lastAB & 0x03) << 2) | (newAB & 0x03);
  int8_t delta = QD_LUT[idx];

#if ENCODER_INVERT_DIR
  delta = -delta;
#endif

  enc_qdSum += delta;
  enc_lastAB = newAB;
}

/*** ==== BUTON ==== ***/
bool lastBtn = true; // pull-up: HIGH serbest, LOW basılı
uint32_t lastBtnChangeMs = 0;
const uint32_t BTN_DEBOUNCE_MS = 20;

// Müzik kontrol butonları
bool lastNextBtn = true;
bool lastPrevBtn = true;
uint32_t lastNextBtnChangeMs = 0;
uint32_t lastPrevBtnChangeMs = 0;

/*** ==== TİTREŞİM FONKSİYONLARI ==== ***/
void vibrateMotor(uint16_t duration) {
  digitalWrite(PIN_VIBRATOR, HIGH);
  delay(duration);
  digitalWrite(PIN_VIBRATOR, LOW);
}

// Çift titreşim (özel efekt)
void vibrateDouble() {
  vibrateMotor(VIBRATION_SHORT);
  delay(50);
  vibrateMotor(VIBRATION_SHORT);
}

// Üçlü titreşim (BLE bağlantısı için)
void vibrateTriple() {
  for(int i = 0; i < 3; i++) {
    vibrateMotor(VIBRATION_SHORT);
    delay(50);
  }
}

/*** ==== HIZLANMA (yumuşatılmış) ==== ***/
static inline uint8_t accelFactor(uint32_t dt_us) {
  if (dt_us < 3000)  return 6;  // çok hızlı
  if (dt_us < 7000)  return 4;
  if (dt_us < 15000) return 2;
  return 1;                    // yavaş
}

static void sendVolumeSteps(int steps, uint8_t mult) {
  if (!bleKeyboard.isConnected()) return;
  
  int total = abs(steps) * mult;
  for (int i = 0; i < total; i++) {
    bleKeyboard.write(steps > 0 ? KEY_MEDIA_VOLUME_UP : KEY_MEDIA_VOLUME_DOWN);
    delay(6); // OS tuşlama aralığı
  }
  
  // Her volume değişikliğinde titreşim
  vibrateMotor(VIBRATION_SHORT);
  lastActivityMs = millis(); // Aktiviteyi kaydet
}

/*** ==== PİL DURUM FONKSİYONLARI ==== ***/
float readBatteryVoltage() {
  // Sadece gerektiğinde ADC'yi etkinleştir (güç tasarrufu)
  int adcValue = analogRead(PIN_BATTERY);
  float voltage = (adcValue * ADC_VREF / ADC_MAX) * VOLTAGE_DIVIDER_RATIO;
  return voltage;
}

uint8_t getBatteryPercentage() {
  float voltage = readBatteryVoltage();
  if (voltage >= BATTERY_MAX_VOLTAGE) return 100;
  if (voltage <= BATTERY_MIN_VOLTAGE) return 0;
  
  uint8_t percentage = (voltage - BATTERY_MIN_VOLTAGE) / 
                      (BATTERY_MAX_VOLTAGE - BATTERY_MIN_VOLTAGE) * 100;
  return percentage;
}

void updateBatteryLevel() {
  static uint32_t lastBatteryUpdate = 0;
  uint32_t now = millis();
  
  // Her 30 saniyede bir pil seviyesini güncelle
  if (now - lastBatteryUpdate >= 30000) {
    lastBatteryUpdate = now;
    if (bleKeyboard.isConnected()) {
      uint8_t batteryLevel = getBatteryPercentage();
      bleKeyboard.setBatteryLevel(batteryLevel);
    }
  }
}

/*** ==== GÜÇ TASARRUFU FONKSİYONLARI ==== ***/
void enterLightSleep() {
  // Light sleep moda geç (BLE bağlantısını korur)
  esp_sleep_enable_timer_wakeup(10 * 1000000); // 10 saniye sonra uyan
  esp_light_sleep_start();
}

bool checkSleepTimeout() {
  uint32_t now = millis();
  if (now - lastActivityMs > SLEEP_TIMEOUT_MS) {
    return true;
  }
  return false;
}

void setup() {
  // CPU frekansını düşür (güç tasarrufu)
  setCpuFrequencyMhz(CPU_FREQ_MHZ);
  
  pinMode(PIN_ENC_A,  INPUT_PULLUP);
  pinMode(PIN_ENC_B,  INPUT_PULLUP);
  pinMode(PIN_ENC_SW, INPUT_PULLUP);
  pinMode(PIN_BTN_NEXT, INPUT_PULLUP);
  pinMode(PIN_BTN_PREV, INPUT_PULLUP);
  pinMode(PIN_BATTERY, INPUT);
  pinMode(PIN_VIBRATOR, OUTPUT);
  digitalWrite(PIN_VIBRATOR, LOW); // Başlangıçta kapalı

  // ADC kalibrasyonu (daha doğru okuma için)
  analogReadResolution(12); // 12-bit çözünürlük
  analogSetAttenuation(ADC_11db); // 0-3.3V range

  // Başlangıç AB durumunu al
  enc_lastAB = ((uint8_t)digitalRead(PIN_ENC_A) << 1) | (uint8_t)digitalRead(PIN_ENC_B);
  enc_lastUs = micros();
  lastActivityMs = millis();

  // İki kanala da CHANGE interrupt
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), enc_isr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), enc_isr, CHANGE);

  bleKeyboard.begin();
  
  // Başlatma titreşimi (cihaz açıldığını belirtir)
  vibrateTriple();
}

void loop() {
  // --- Güç tasarrufu kontrolü ---
  if (checkSleepTimeout()) {
    if (bleKeyboard.isConnected()) {
      enterLightSleep();
      lastActivityMs = millis(); // Uyanınca aktivite zamanını sıfırla
    }
  }
  
  // --- Enkoder tam-detent adımlarını üret ---
  static uint32_t lastStepUs = 0;
  int16_t qd;
  noInterrupts();
  qd = enc_qdSum;
  enc_qdSum = 0;
  interrupts();

  // qd: yarım-adım toplamı. Her +/-4 → 1 detent
  int detents = 0;
  while (qd >= DETENT_STEPS) { detents++; qd -= DETENT_STEPS; }
  while (qd <= -DETENT_STEPS){ detents--; qd += DETENT_STEPS; }

  // Artakalan yarım-adımları geri bırak (kaybolmasın)
  if (qd != 0) {
    noInterrupts();
    enc_qdSum += qd;
    interrupts();
  }

  if (detents != 0) {
    uint32_t now = micros();
    uint32_t dt  = (lastStepUs == 0) ? 20000 : (now - lastStepUs);
    lastStepUs = now;

    uint8_t mult = accelFactor(dt);
    sendVolumeSteps(detents, mult);
  }

  // --- Buton: Play/Pause ---
  bool btn = digitalRead(PIN_ENC_SW);
  uint32_t ms = millis();
  if (btn != lastBtn && (ms - lastBtnChangeMs) > BTN_DEBOUNCE_MS) {
    lastBtnChangeMs = ms;
    lastBtn = btn;
    if (btn == LOW && bleKeyboard.isConnected()) {
      bleKeyboard.write(KEY_MEDIA_PLAY_PAUSE);
      vibrateMotor(VIBRATION_MEDIUM); // Orta titreşim
      lastActivityMs = ms;
    }
  }

  // --- Next Track Button ---
  bool nextBtn = digitalRead(PIN_BTN_NEXT);
  if (nextBtn != lastNextBtn && (ms - lastNextBtnChangeMs) > BTN_DEBOUNCE_MS) {
    lastNextBtnChangeMs = ms;
    lastNextBtn = nextBtn;
    if (nextBtn == LOW && bleKeyboard.isConnected()) {
      bleKeyboard.write(KEY_MEDIA_NEXT_TRACK);
      vibrateDouble(); // Çift titreşim (ileri)
      lastActivityMs = ms;
    }
  }

  // --- Previous Track Button ---
  bool prevBtn = digitalRead(PIN_BTN_PREV);
  if (prevBtn != lastPrevBtn && (ms - lastPrevBtnChangeMs) > BTN_DEBOUNCE_MS) {
    lastPrevBtnChangeMs = ms;
    lastPrevBtn = prevBtn;
    if (prevBtn == LOW && bleKeyboard.isConnected()) {
      bleKeyboard.write(KEY_MEDIA_PREVIOUS_TRACK);
      vibrateDouble(); // Çift titreşim (geri)
      lastActivityMs = ms;
    }
  }

  // --- BLE bağlantı durumu kontrolü ---
  static bool wasConnected = false;
  bool isConnected = bleKeyboard.isConnected();
  if (isConnected && !wasConnected) {
    // Yeni bağlantı kuruldu
    vibrateTriple(); // Üçlü titreşim
  }
  wasConnected = isConnected;

  // --- Pil seviyesi güncelle ---
  updateBatteryLevel();

  delay(1);
}
