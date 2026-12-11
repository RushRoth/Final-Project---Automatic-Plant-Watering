#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <U8g2lib.h>
#include <DHT.h>
#include <cmath>

namespace {
constexpr uint8_t AUTO_PIN = 5;
constexpr uint8_t MANUAL_PIN = 6;
constexpr uint8_t SET_PIN = 9;
constexpr uint8_t FLOAT_PIN = 10;
constexpr uint8_t PUMP_PIN = 11;
constexpr uint8_t DHT_PIN = 12;
constexpr uint8_t SOIL_PIN = A0;

// Mount/verify the float so it closes to GND when water is sufficient.
// An open switch or disconnected float then blocks the pump.
constexpr uint8_t WATER_OK_LEVEL = HIGH;
constexpr uint32_t PULSE_MS = 4000;
constexpr uint32_t SOAK_MS = 60000; // Use 5000 for a supervised class demo.
constexpr uint32_t FLOAT_SETTLE_MS = 200;
constexpr uint32_t SOIL_INTERVAL_MS = 250;
constexpr uint32_t AIR_INTERVAL_MS = 2500;
constexpr uint32_t SCREEN_INTERVAL_MS = 250;
constexpr int MAX_AUTO_PULSES = 3;
constexpr int RESET_MARGIN = 5;
constexpr int MIN_CAL_SPAN = 100;

U8G2_SSD1309_128X64_NONAME0_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE);
DHT air(DHT_PIN, DHT22);
Preferences settings;

struct Button {
  explicit Button(uint8_t gpio) : pin(gpio) {}

  void begin() {
    pinMode(pin, INPUT_PULLUP);
    raw = stable = digitalRead(pin);
  }

  bool pressed(uint32_t now) {
    const uint8_t reading = digitalRead(pin);
    if (reading != raw) {
      raw = reading;
      changedAt = now;
    }
    if (raw != stable && now - changedAt >= 30) {
      stable = raw;
      return stable == LOW;
    }
    return false;
  }

  uint8_t pin;
  uint8_t raw = HIGH;
  uint8_t stable = HIGH;
  uint32_t changedAt = 0;
};

Button autoButton(AUTO_PIN), manualButton(MANUAL_PIN), setButton(SET_PIN);
enum class PumpMode { Off, Manual, Automatic };
PumpMode pump = PumpMode::Off;
bool autoEnabled = false, tankOK = false, floatTiming = false;
bool oledReady = false, preferencesReady = false;
bool pulseScreenShown = false, thresholdDirty = false;
int dryRaw = -1, wetRaw = -1, soilRaw = 0, soilPercent = -1;
int threshold = 35, autoPulses = 0;
float temperature = NAN, humidity = NAN;
uint32_t floatOKSince = 0, pumpStarted = 0, lastStop = 0;
uint32_t lastSoil = 0, lastAir = 0, lastScreen = 0;

int readSoil() {
  int sum = 0;
  for (int i = 0; i < 8; ++i) sum += analogRead(SOIL_PIN);
  return sum / 8;
}

void updateSoilPercent() {
  if (dryRaw < 0 || wetRaw < 0 || abs(wetRaw - dryRaw) < MIN_CAL_SPAN) {
    soilPercent = -1;
    return;
  }
  const int percent = (soilRaw - dryRaw) * 100 / (wetRaw - dryRaw);
  soilPercent = constrain(percent, 0, 100);
}

void stopPump(uint32_t now) {
  digitalWrite(PUMP_PIN, LOW);
  if (pump == PumpMode::Off) return;
  pump = PumpMode::Off;
  lastStop = now;
  Serial.println("Pump OFF");
}

void updateTank(uint32_t now) {
  if (digitalRead(FLOAT_PIN) != WATER_OK_LEVEL) {
    floatTiming = false;
    tankOK = false;
    stopPump(now);
    return;
  }

  if (!floatTiming) {
    floatTiming = true;
    floatOKSince = now;
  }
  if (!tankOK && now - floatOKSince >= FLOAT_SETTLE_MS) {
    tankOK = true;
    lastStop = now;
  }
}

void startPump(PumpMode request, uint32_t now) {
  if (pump != PumpMode::Off || !tankOK || digitalRead(FLOAT_PIN) != WATER_OK_LEVEL) return;
  pump = request;
  pumpStarted = now;
  pulseScreenShown = false;
  if (request == PumpMode::Automatic) ++autoPulses;
  digitalWrite(PUMP_PIN, HIGH);
  Serial.println(request == PumpMode::Manual ? "Pump ON (manual)" : "Pump ON (auto)");
}

void servicePump(uint32_t now) {
  updateTank(now);
  if (pump != PumpMode::Off && now - pumpStarted >= PULSE_MS) stopPump(now);
  if (pump == PumpMode::Automatic && soilPercent >= threshold + RESET_MARGIN) stopPump(now);
  if (soilPercent >= threshold + RESET_MARGIN) autoPulses = 0;
}

bool i2cResponds(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission() == 0;
}

void drawDisplay(uint32_t now) {
  if (!oledReady) return;
  char line[32];

  oled.clearBuffer();
  oled.setFont(u8g2_font_6x10_tf);
  oled.drawStr(0, 9, "PLANT WATERER");

  if (soilPercent < 0) snprintf(line, sizeof(line), "Soil:--  Set:%d%%", threshold);
  else snprintf(line, sizeof(line), "Soil:%d%%  Set:%d%%", soilPercent, threshold);
  oled.drawStr(0, 20, line);

  if (std::isfinite(temperature) && std::isfinite(humidity)) {
    snprintf(line, sizeof(line), "%.1fC  RH:%.0f%%", temperature, humidity);
  } else {
    snprintf(line, sizeof(line), "Air:--  RH:--");
  }
  oled.drawStr(0, 31, line);

  snprintf(line, sizeof(line), "Tank:%s  Pump:%s", tankOK ? "OK" : "LOW", pump == PumpMode::Off ? "OFF" : "ON");
  oled.drawStr(0, 42, line);
  const char *status = "READY";
  if (!tankOK) status = "REFILL";
  else if (pump != PumpMode::Off) status = "WATERING";
  else if (soilPercent < 0) status = "CAL SOIL";
  else if (autoEnabled && autoPulses >= MAX_AUTO_PULSES) status = "CYCLE LIMIT";
  else if (autoEnabled && now - lastStop < SOAK_MS) status = "SOAK WAIT";
  snprintf(line, sizeof(line), "%s %s", autoEnabled ? "AUTO" : "MANUAL", status);
  oled.drawStr(0, 55, line);
  oled.sendBuffer();
}

void handleCalibration(uint32_t now) {
  if (!Serial.available()) return;
  const int command = Serial.read();
  if (command != 'd' && command != 'w') return;
  stopPump(now);
  autoEnabled = false;
  autoPulses = 0;
  soilRaw = readSoil();

  if (command == 'd') {
    dryRaw = soilRaw;
    if (preferencesReady) settings.putInt("dry", dryRaw);
  } else {
    wetRaw = soilRaw;
    if (preferencesReady) settings.putInt("wet", wetRaw);
  }
  updateSoilPercent();
  Serial.printf("Calibration: dry=%d wet=%d. %s\n", dryRaw, wetRaw,
                soilPercent >= 0 ? "Ready. Press AUTO to arm." : "Need both endpoints at least 100 counts apart.");
}

void handleButtons(uint32_t now) {
  const bool autoPressed = autoButton.pressed(now);
  const bool manualPressed = manualButton.pressed(now);
  const bool setPressed = setButton.pressed(now);

  if (autoPressed) {
    stopPump(now);
    autoEnabled = !autoEnabled && soilPercent >= 0;
    autoPulses = 0;
    lastStop = now;
    if (soilPercent < 0) Serial.println("Calibrate soil before using AUTO.");
  } else if (manualPressed) {
    if (pump != PumpMode::Off) stopPump(now);
    else if (!tankOK) Serial.println("Manual watering blocked: tank low or float open.");
    else startPump(PumpMode::Manual, now);
  }

  if (setPressed) {
    threshold += 10;
    if (threshold > 55) threshold = 25;
    thresholdDirty = true;
    Serial.printf("Watering threshold: %d%%\n", threshold);
  }
}
} // namespace

void setup() {
  digitalWrite(PUMP_PIN, LOW);
  pinMode(PUMP_PIN, OUTPUT);
  digitalWrite(PUMP_PIN, LOW);
  pinMode(FLOAT_PIN, INPUT_PULLUP);
  autoButton.begin();
  manualButton.begin();
  setButton.begin();
  Serial.begin(115200);
  analogReadResolution(12);
  air.begin();

  preferencesReady = settings.begin("plantwater", false);
  if (preferencesReady) {
    dryRaw = settings.getInt("dry", -1);
    wetRaw = settings.getInt("wet", -1);
    threshold = settings.getInt("threshold", 35);
    if (threshold != 25 && threshold != 35 && threshold != 45 && threshold != 55) threshold = 35;
  }
  soilRaw = readSoil();
  updateSoilPercent();

  Wire.begin(SDA, SCL);
  Wire.setTimeOut(25);
  uint8_t oledAddress = 0;
  if (i2cResponds(0x3C)) oledAddress = 0x3C;
  else if (i2cResponds(0x3D)) oledAddress = 0x3D;
  if (oledAddress) {
    oled.setI2CAddress(oledAddress << 1);
    oled.setBusClock(100000);
    oled.begin();
    oledReady = true;
  }
  lastStop = millis();
  Serial.printf("OLED I2C: 0x%02X (00 = missing). AUTO starts disarmed.\n", oledAddress);
  Serial.println("Calibration commands: d = dry soil, w = watered and drained soil.");
  if (!preferencesReady) Serial.println("Settings storage unavailable. Calibration lasts until restart.");
}

void loop() {
  uint32_t now = millis();
  servicePump(now);

  if (now - lastSoil >= SOIL_INTERVAL_MS) {
    lastSoil = now;
    soilRaw = readSoil();
    updateSoilPercent();
  }

  handleCalibration(now);
  handleButtons(now);
  now = millis();
  servicePump(now);
  if (autoEnabled && soilPercent >= 0 && soilPercent < threshold &&
      autoPulses < MAX_AUTO_PULSES && now - lastStop >= SOAK_MS) {
    startPump(PumpMode::Automatic, now);
  }

  // Keep slow display and DHT transactions out of an active pump pulse.
  if (pump != PumpMode::Off) {
    if (!pulseScreenShown) {
      pulseScreenShown = true;
      drawDisplay(now);
      servicePump(millis());
    }
    delay(5);
    return;
  }

  if (thresholdDirty) {
    thresholdDirty = false;
    if (preferencesReady) settings.putInt("threshold", threshold);
  }

  if (now - lastAir >= AIR_INTERVAL_MS) {
    lastAir = now;
    temperature = air.readTemperature();
    humidity = air.readHumidity();
    Serial.printf("Soil raw=%d (%d%%) | Float GPIO10=%d Tank=%s | Air=%.1fC RH=%.0f%%\n",
                  soilRaw, soilPercent, digitalRead(FLOAT_PIN), tankOK ? "OK" : "LOW",
                  temperature, humidity);
  }
  if (now - lastScreen >= SCREEN_INTERVAL_MS) {
    lastScreen = now;
    drawDisplay(now);
  }
  delay(5);
}
