/*
  Portable low-power heart-rate monitor
  ESP32 D1 Mini + MAX30102 + 1.3" OLED (SH1106) + active buzzer

  Nesrine Selmi & Khadija Azzaz - ENICarthage, 2025-2026
  Educational prototype. Not a medical device.
*/
#include <Wire.h>
#include <U8g2lib.h>
#include <MAX30105.h>          // SparkFun MAX3010x library (also drives the MAX30102)
#include <spo2_algorithm.h>    // SpO2 algorithm shipped with the same library
#include "driver/rtc_io.h"
#include "ppg.h"

// ---------- Configuration ----------
constexpr int PIN_SDA = 21, PIN_SCL = 22, PIN_BUZZER = 13;

// Deep Sleep needs a push button between PIN_WAKE and GND.
// Keep 0 if the button is not wired: the board could then only wake up by a reset.
#define ENABLE_DEEP_SLEEP 0
constexpr gpio_num_t PIN_WAKE = GPIO_NUM_33;            // must be an RTC-capable GPIO
constexpr uint32_t SLEEP_AFTER_MS = 15000;              // without a finger

// If the screen is an SSD1309, use U8G2_SSD1309_128X64_NONAME0_F_HW_I2C instead.
U8G2_SH1106_128X64_NONAME_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE);
MAX30105 sensor;

ppg::FingerDetector finger;
ppg::HeartRate heart;
ppg::Stabilizer bpmFilter, spo2Filter;
ppg::Alarm alarmLogic;

// The SpO2 algorithm expects 100 samples at 25 Hz: one sample out of 4 is kept.
constexpr int SPO2_LEN = 100, SPO2_DECIMATION = ppg::FS / 25;
uint32_t irBuf[SPO2_LEN], redBuf[SPO2_LEN];
int spo2Count = 0;

bool fingerPresent = false;
int samplesSinceUpdate = 0;
uint32_t sampleIndex = 0, lastFingerMs = 0;
int oledRow = 8;                                        // 8 = nothing left to send

// ---------- Display ----------
// Sending the whole screen takes longer than the library's 4-sample buffer allows,
// so the frame is sent one 8-pixel row at a time, between two sensor readings.
void pushFrame() { oledRow = 0; }

void refreshOled() {
  if (oledRow < 8) oled.updateDisplayArea(0, oledRow++, 16, 1);
}

void showMessage(const char *line1, const char *line2) {
  oled.clearBuffer();
  oled.setFont(u8g2_font_helvB12_tf);
  oled.drawStr(4, 28, line1);
  oled.setFont(u8g2_font_6x12_tf);
  oled.drawStr(4, 48, line2);
  pushFrame();
}

void showReadings() {
  const float bpm = bpmFilter.value(), spo2 = spo2Filter.value();
  char text[16];
  oled.clearBuffer();

  // Heart icon
  oled.drawDisc(8, 18, 4);
  oled.drawDisc(16, 18, 4);
  oled.drawTriangle(4, 20, 20, 20, 12, 30);

  oled.setFont(u8g2_font_logisoso24_tn);
  if (bpm > 0) snprintf(text, sizeof text, "%d", (int)lroundf(bpm));
  else snprintf(text, sizeof text, "--");
  oled.drawStr(30, 34, text);
  oled.setFont(u8g2_font_6x12_tf);
  oled.drawStr(86, 34, "BPM");

  if (spo2 > 0) snprintf(text, sizeof text, "SpO2: %d %%", (int)lroundf(spo2));
  else snprintf(text, sizeof text, "SpO2: --");
  oled.drawStr(4, 60, text);

  static bool blink = false;
  blink = !blink;
  if (alarmLogic.active() && blink) oled.drawStr(84, 60, "ALARME");
  pushFrame();
}

// ---------- Measurement ----------
void resetMeasurement() {
  heart.reset();
  bpmFilter.reset();
  spo2Filter.reset();
  alarmLogic.reset();
  spo2Count = samplesSinceUpdate = 0;
  sampleIndex = 0;
  digitalWrite(PIN_BUZZER, LOW);
}

void feedSample(uint32_t red, uint32_t ir) {
  const bool present = finger.update(ir);
  if (present != fingerPresent) {
    fingerPresent = present;
    resetMeasurement();
    if (present) showMessage("Mesure...", "Ne bougez pas");
    else showMessage("Pret", "Posez le doigt");
  }
  if (!present) return;

  lastFingerMs = millis();
  heart.feedSample(ir);
  samplesSinceUpdate++;

  if (sampleIndex++ % SPO2_DECIMATION == 0) {
    if (spo2Count == SPO2_LEN) {                        // slide by one sample
      memmove(irBuf, irBuf + 1, (SPO2_LEN - 1) * sizeof irBuf[0]);
      memmove(redBuf, redBuf + 1, (SPO2_LEN - 1) * sizeof redBuf[0]);
      spo2Count--;
    }
    irBuf[spo2Count] = ir;
    redBuf[spo2Count++] = red;
  }
}

float computeSpO2() {
  if (spo2Count < SPO2_LEN) return 0;
  int32_t spo2, hr;
  int8_t spo2Valid, hrValid;
  maxim_heart_rate_and_oxygen_saturation(irBuf, SPO2_LEN, redBuf, &spo2, &spo2Valid, &hr, &hrValid);
  return (spo2Valid && spo2 > 0 && spo2 <= 100) ? spo2 : 0;
}

void evaluateAlarm(float bpm, float spo2) {
  digitalWrite(PIN_BUZZER, alarmLogic.evaluate(bpm, spo2) ? HIGH : LOW);
}

// Once per second
void updateMeasurement() {
  const float bpm = heart.detectBPM(), spo2 = computeSpO2();
  const float shownBpm = bpm > 0 ? bpmFilter.update(bpm) : 0;
  const float shownSpo2 = spo2 > 0 ? spo2Filter.update(spo2) : 0;
  evaluateAlarm(shownBpm, shownSpo2);                   // only fresh values count
  if (bpmFilter.value() > 0 || spo2Filter.value() > 0) showReadings();
  Serial.printf("BPM=%.1f SpO2=%.1f alarm=%d\n", bpmFilter.value(), spo2Filter.value(), alarmLogic.active());
}

// ---------- Energy ----------
void enterDeepSleep() {
  digitalWrite(PIN_BUZZER, LOW);
  sensor.shutDown();
  oled.setPowerSave(1);
  while (digitalRead(PIN_WAKE) == LOW) delay(10);       // wait for the button release
  rtc_gpio_pullup_en(PIN_WAKE);
  rtc_gpio_pulldown_dis(PIN_WAKE);
  esp_sleep_enable_ext0_wakeup(PIN_WAKE, 0);
  esp_deep_sleep_start();                               // wakes up through setup()
}

// ---------- Arduino ----------
void setup() {
  Serial.begin(115200);
  setCpuFrequencyMhz(80);                               // enough here, and draws less than 240 MHz
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
#if ENABLE_DEEP_SLEEP
  rtc_gpio_deinit(PIN_WAKE);
  pinMode(PIN_WAKE, INPUT_PULLUP);
#endif

  Wire.begin(PIN_SDA, PIN_SCL);
  oled.setBusClock(400000);
  oled.begin();

  if (!sensor.begin(Wire, I2C_SPEED_FAST)) {            // address 0x57
    showMessage("Erreur", "MAX30102 absent");
    oled.sendBuffer();
    while (true) delay(1000);
  }
  // LED current, 4-sample average, red + IR, 400 Hz, 411 us, 4096 nA => 100 samples/s
  sensor.setup(0x3F, 4, 2, 400, 411, 4096);

  showMessage("Pret", "Posez le doigt");
  lastFingerMs = millis();
}

void loop() {
  sensor.check();
  while (sensor.available()) {
    feedSample(sensor.getFIFORed(), sensor.getFIFOIR());
    sensor.nextSample();
  }
  if (samplesSinceUpdate >= ppg::FS) {
    samplesSinceUpdate = 0;
    updateMeasurement();
  }
  refreshOled();

#if ENABLE_DEEP_SLEEP
  if (!fingerPresent && millis() - lastFingerMs > SLEEP_AFTER_MS) enterDeepSleep();
#endif
}
