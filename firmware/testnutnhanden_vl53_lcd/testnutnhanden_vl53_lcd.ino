#include <Arduino.h>
#include <Adafruit_VL53L0X.h>
#include <SoftWire.h>
#include <Wire.h>
#include <stdio.h>
#include <string.h>

// Test VL53LDK va LCD 20x4. De bang tai trong khi cap nguon de lay moc.
constexpr uint8_t LCD_COLUMNS = 20;
constexpr uint8_t LCD_ROWS = 4;
constexpr uint8_t LCD_ADDRESS = 0;  // Tu thu 0x27 va 0x3F.

enum class LaserState { Calibrating, Collecting, Valid, Invalid, Offline };

struct LaserReading {
  uint16_t referenceMm = 0;
  int16_t distanceMm = -1;
  int16_t heightMm = -1;
  LaserState state = LaserState::Calibrating;
};

class LaserHeight {
public:
  void begin() {
    Wire.setSDA(PB9);
    Wire.setSCL(PB8);
    Wire.begin();
    Wire.setClock(100000);
    startSensor();
  }

  void clearSamples() {
    nextSample = 0;
    sampleCount = 0;
  }

  void clearReading(uint32_t now) {
    clearSamples();
    shown.referenceMm = referenceMm;
    shown.distanceMm = -1;
    shown.heightMm = -1;
    shown.state = !measuring ? LaserState::Offline
                             : (referenceMm == 0 ? LaserState::Calibrating : LaserState::Collecting);
    lastResultAt = now;
  }

  const LaserReading &reading() const { return shown; }

  void update(uint32_t now, bool running) {
    if (!measuring) {
      // Khoi tao lai co the mat thoi gian; chi thu khi motor da dung.
      if (!running && now - retryAt >= RETRY_MS) {
        startSensor();
      }
      return;
    }
    if (now - lastPollAt < POLL_MS) {
      return;
    }
    lastPollAt = now;

    if (running && referenceMm != 0 && now - lastResultAt >= SAMPLE_WINDOW_MS &&
        (shown.state == LaserState::Valid || shown.state == LaserState::Collecting)) {
      invalidate();
    }

    const bool frameReady = sensor.isRangeComplete();
    if (sensor.Status != VL53L0X_ERROR_NONE) {
      handleFault(now, running);
      return;
    }
    if (!frameReady) {
      if (now - lastFrameAt >= FRAME_TIMEOUT_MS) {
        handleFault(now, running);
      }
      return;
    }

    VL53L0X_RangingMeasurementData_t result{};
    if (sensor.getRangingMeasurement(&result, false) != VL53L0X_ERROR_NONE ||
        sensor.clearInterruptMask(false) != VL53L0X_ERROR_NONE) {
      handleFault(now, running);
      return;
    }
    lastFrameAt = now;

    // Chi lay moc khi dung. Sau khi co moc, chi cap nhat so do trong RUN.
    const bool acceptSample = running ? referenceMm != 0 : referenceMm == 0;
    if (!acceptSample || result.RangeStatus != 0 ||
        result.RangeMilliMeter < 30 || result.RangeMilliMeter > 500) {
      return;
    }

    samples[nextSample] = result.RangeMilliMeter;
    sampleTimes[nextSample] = now;
    nextSample = (nextSample + 1) % SAMPLE_COUNT;
    if (sampleCount < SAMPLE_COUNT) {
      ++sampleCount;
    }
    if (sampleCount < SAMPLE_COUNT || now - sampleTimes[nextSample] >= SAMPLE_WINDOW_MS) {
      return;
    }

    const uint16_t distance = medianDistance();
    if (referenceMm == 0) {
      referenceMm = distance;
      clearSamples();
      return;
    }

    const int difference = int(referenceMm) - int(distance);
    if (difference < -10) {
      invalidate();
      shown.distanceMm = distance;
      return;
    }

    shown.distanceMm = distance;
    shown.heightMm = difference > 0 ? difference : 0;
    shown.state = LaserState::Valid;
    lastResultAt = now;
  }

private:
  static constexpr uint8_t SAMPLE_COUNT = 5;
  static constexpr uint32_t POLL_MS = 10;
  static constexpr uint32_t SAMPLE_WINDOW_MS = 600;
  static constexpr uint32_t FRAME_TIMEOUT_MS = 700;
  static constexpr uint32_t RETRY_MS = 1000;

  Adafruit_VL53L0X sensor;
  LaserReading shown;
  uint16_t referenceMm = 0;
  uint16_t samples[SAMPLE_COUNT] = {};
  uint32_t sampleTimes[SAMPLE_COUNT] = {};
  uint8_t nextSample = 0;
  uint8_t sampleCount = 0;
  bool measuring = false;
  bool needsStop = false;
  uint32_t lastFrameAt = 0;
  uint32_t lastPollAt = 0;
  uint32_t lastResultAt = 0;
  uint32_t retryAt = 0;

  void startSensor() {
    if (needsStop) {
      sensor.stopMeasurement(false);
      needsStop = false;
    }
    measuring = sensor.begin(0x29, false, &Wire) &&
                sensor.setMeasurementTimingBudgetMicroSeconds(33000) &&
                sensor.startRangeContinuous(50);
    clearSamples();
    const uint32_t now = millis();
    lastPollAt = now;
    lastFrameAt = now;
    retryAt = now;
  }

  void handleFault(uint32_t now, bool running) {
    measuring = false;
    needsStop = true;
    retryAt = now;
    clearSamples();
    if (running) {
      shown.distanceMm = -1;
      shown.heightMm = -1;
      shown.state = LaserState::Offline;
    }
  }

  void invalidate() {
    shown.distanceMm = -1;
    shown.heightMm = -1;
    shown.state = LaserState::Invalid;
  }

  uint16_t medianDistance() const {
    uint16_t sorted[SAMPLE_COUNT];
    memcpy(sorted, samples, sizeof(sorted));
    for (uint8_t i = 1; i < SAMPLE_COUNT; ++i) {
      const uint16_t value = sorted[i];
      uint8_t j = i;
      for (; j > 0 && sorted[j - 1] > value; --j) {
        sorted[j] = sorted[j - 1];
      }
      sorted[j] = value;
    }
    return sorted[SAMPLE_COUNT / 2];
  }
};

LaserHeight laser;

class ConveyorLcdDisplay {
public:
  void begin() {
    bus.enablePullups(false);
    bus.setDelay_us(5);
    bus.setTimeout_ms(2);
    bus.begin();

    if (LCD_ADDRESS != 0) {
      address = probe(LCD_ADDRESS) ? LCD_ADDRESS : 0;
    } else if (probe(0x27)) {
      address = 0x27;
    } else if (probe(0x3F)) {
      address = 0x3F;
    }
    if (address == 0) {
      return;
    }

    delay(50);
    if (!send(0x30, true)) return;
    delay(5);
    if (!send(0x30, true)) return;
    delayMicroseconds(150);
    if (!send(0x30, true)) return;
    delayMicroseconds(150);
    if (!send(0x20, true)) return;
    if (!send(0x28) || !send(0x08) || !send(0x01)) return;
    delay(2);
    ready = send(0x06) && send(0x08);
  }

  void clearOnNextStart() {
    clearPending = true;
  }

  void setActive(bool on, uint32_t now) {
    if (!ready || on == active) {
      return;
    }

    if (on && clearPending) {
      if (!send(0x01)) {
        ready = false;
        return;
      }
      delay(2);
      memset(displayed, 0, sizeof(displayed));
      clearPending = false;
    }

    active = on;
    refreshNeeded = on;
    if (on) {
      viewStartedAt = now;
    }
    ready = send(on ? 0x0C : 0x08);
  }

  void update(uint32_t now, const char *status,
              uint32_t adc, int setting, int duty, uint32_t ticks,
              int rpmTenths, uint32_t productCount, const LaserReading &height) {
    if (!ready || !active) {
      return;
    }

    if (refreshNeeded || now - lastRefresh >= 150) {
      refreshNeeded = false;
      lastRefresh = now;
      char line[32];

      snprintf(line, sizeof(line), "%s SP:%lu", status,
               static_cast<unsigned long>(productCount));
      setLine(0, line);
      snprintf(line, sizeof(line), "DAT:%3d%% PWM:%3d%%", setting, duty);
      setLine(1, line);

      formatDiagnostics(line, sizeof(line), now, adc, ticks, rpmTenths, height);
      setLine(2, line);
      formatHeight(line, sizeof(line), height);
      setLine(3, line);
    }

    writeChangedCharacter();
  }

private:
  SoftWire bus{PB6, PB7};  // SDA, SCL
  const uint8_t RS = 0x01;
  const uint8_t ENABLE = 0x04;
  const uint8_t BACKLIGHT = 0x08;
  const uint8_t ROW_OFFSET[4] = {0x00, 0x40, 0x14, 0x54};

  uint8_t address = 0;
  bool ready = false;
  bool active = false;
  bool clearPending = false;
  bool refreshNeeded = false;
  uint32_t viewStartedAt = 0;
  uint32_t lastRefresh = 0;
  char desired[LCD_ROWS][LCD_COLUMNS] = {};
  char displayed[LCD_ROWS][LCD_COLUMNS] = {};

  void formatDiagnostics(char *line, size_t size, uint32_t now, uint32_t adc,
                         uint32_t ticks, int rpmTenths, const LaserReading &height) const {
    char rpm[12] = "---";
    if (rpmTenths >= 0) {
      snprintf(rpm, sizeof(rpm), "%d.%d", rpmTenths / 10, rpmTenths % 10);
    }

    const uint32_t pageTime = (now - viewStartedAt) % 8000;
    if (pageTime < 4000) {
      char distance[7] = "---";
      char reference[6] = "---";
      if (height.distanceMm >= 0) {
        snprintf(distance, sizeof(distance), "%d", height.distanceMm);
      }
      if (height.referenceMm != 0) {
        snprintf(reference, sizeof(reference), "%u", static_cast<unsigned>(height.referenceMm));
      }
      snprintf(line, size, "R:%s D:%s M:%s", rpm, distance, reference);
    } else if (pageTime < 6000) {
      snprintf(line, size, "RPM:%s X:%lu", rpm, static_cast<unsigned long>(ticks));
    } else {
      snprintf(line, size, "RPM:%s A:%lu", rpm, static_cast<unsigned long>(adc));
    }
  }

  static const char *heightLabel(int16_t height) {
    if (height < 10) return "TRONG";
    if (height < 37) return "THAP";
    if (height < 57) return "TRUNG BINH";
    return "CAO";
  }

  static void formatHeight(char *line, size_t size, const LaserReading &height) {
    switch (height.state) {
      case LaserState::Calibrating:
        snprintf(line, size, "TOF: STOP LAY MOC");
        break;
      case LaserState::Collecting:
        snprintf(line, size, "TOF: DANG DO");
        break;
      case LaserState::Invalid:
        snprintf(line, size, "TOF: MAU LOI");
        break;
      case LaserState::Offline:
        snprintf(line, size, "TOF: KIEM TRA");
        break;
      case LaserState::Valid:
        snprintf(line, size, "H:%dmm %s", height.heightMm, heightLabel(height.heightMm));
        break;
    }
  }

  bool probe(uint8_t addr) {
    const bool found = bus.startWrite(addr) == SoftWire::ack;
    bus.stop();
    return found;
  }

  bool nibble(uint8_t value, uint8_t mode) {
    const uint8_t bits = (value & 0xF0) | (active ? BACKLIGHT : 0) | mode;
    return bus.llWrite(bits) == SoftWire::ack &&
           bus.llWrite(bits | ENABLE) == SoftWire::ack &&
           bus.llWrite(bits) == SoftWire::ack;
  }

  bool send(uint8_t value, bool highNibbleOnly = false) {
    const bool ok = bus.startWrite(address) == SoftWire::ack &&
        nibble(value, 0) &&
        (highNibbleOnly || nibble(value << 4, 0));
    return bus.stop() == SoftWire::ack && ok;
  }

  void setLine(uint8_t row, const char *label) {
    memset(desired[row], ' ', LCD_COLUMNS);
    const size_t length = strlen(label);
    memcpy(desired[row], label, length < LCD_COLUMNS ? length : LCD_COLUMNS);
  }

  void writeChangedCharacter() {
    for (uint8_t row = 0; row < LCD_ROWS; ++row) {
      for (uint8_t col = 0; col < LCD_COLUMNS; ++col) {
        const char value = desired[row][col];
        if (value == displayed[row][col]) {
          continue;
        }

        const uint8_t command = 0x80 | (ROW_OFFSET[row] + col);
        const uint8_t data = static_cast<uint8_t>(value);
        const bool ok = bus.startWrite(address) == SoftWire::ack &&
            nibble(command, 0) && nibble(command << 4, 0) &&
            nibble(data, RS) && nibble(data << 4, RS);

        if (bus.stop() == SoftWire::ack && ok) {
          displayed[row][col] = value;
        } else {
          ready = false;
        }
        return;
      }
    }
  }
};

ConveyorLcdDisplay lcd;

constexpr uint32_t START_STOP_PIN = PA3;
constexpr uint32_t RESET_PIN = PA5;
constexpr uint32_t POT_PIN = PA6;
constexpr uint32_t OBJECT_SENSOR_PIN = PA2;
constexpr bool SENSOR_ACTIVE_LOW = true;
constexpr uint32_t SENSOR_DEBOUNCE_MS = 10;
constexpr uint32_t PRODUCT_FLASH_MS = 500;
constexpr uint32_t GREEN_PIN = PB10;
constexpr uint32_t RED_PIN = PB0;
constexpr uint32_t YELLOW_PIN = PB1;
constexpr uint32_t BUZZER_PIN = PB11;

constexpr uint32_t MOTOR_ENA_PIN = PA8;
constexpr uint32_t MOTOR_IN1_PIN = PB12;
constexpr uint32_t MOTOR_IN2_PIN = PB13;
constexpr uint32_t ENCODER_A_PIN = PA0;
constexpr uint32_t ENCODER_B_PIN = PA1;

// Thay 240.0f bang so xung do tren mot vong truc ra.
constexpr float COUNTS_PER_OUTPUT_REV = 4287.0f;
constexpr bool ENABLE_RPM_FEEDBACK = true;
constexpr float MAX_TARGET_RPM = 35.0f;
constexpr float KP_PWM_PER_RPM = 1.8f;
constexpr float MAX_PWM_CORRECTION = 55.0f;

constexpr uint32_t ADC_MAX = 4095;
constexpr uint32_t PWM_MAX = 255;
constexpr uint32_t PWM_BASE_LIMIT = PWM_MAX * 95 / 100;
constexpr uint32_t PWM_LIMIT = PWM_MAX;
constexpr uint32_t POT_DEAD_ZONE = 40;
constexpr uint32_t RPM_SAMPLE_MS = 250;
constexpr uint32_t START_BEEP_MS = 100;
constexpr uint32_t STOP_BEEP_MS = 200;

struct Button {
  explicit Button(uint32_t gpio, uint32_t debounce = 25, bool activeLow = true)
      : pin(gpio), debounceMs(debounce), activeLevel(activeLow ? LOW : HIGH) {}

  void begin() {
    pinMode(pin, INPUT_PULLUP);
    restart(millis());
  }

  void restart(uint32_t now) {
    ready = false;
    stablePressed = false;
    lastReading = digitalRead(pin) == activeLevel;
    changedAt = now;
  }

  bool update(uint32_t now) {
    const bool down = digitalRead(pin) == activeLevel;
    if (down != lastReading) {
      lastReading = down;
      changedAt = now;
    }

    if ((!ready || down != stablePressed) && now - changedAt >= debounceMs) {
      stablePressed = down;
      ready = true;
      return true;
    }
    return false;
  }

  bool justPressed(uint32_t now) {
    return update(now) && stablePressed;
  }

  const uint32_t pin;
  const uint32_t debounceMs;
  const int activeLevel;
  bool ready = false;
  bool lastReading = false;
  bool stablePressed = false;
  uint32_t changedAt = 0;
};

Button startStopButton(START_STOP_PIN);
Button resetButton(RESET_PIN);
Button objectSensor(OBJECT_SENSOR_PIN, SENSOR_DEBOUNCE_MS, SENSOR_ACTIVE_LOW);

uint32_t productCount = 0;
bool sensorArmed = false;

enum class Lamp { Off, Green, Red };
void showLamp(Lamp next);

Lamp currentLamp = Lamp::Off;
bool running = false;
bool startStopArmed = false;
bool productFlashActive = false;
uint32_t beepDuration = 0;
uint32_t beepAt = 0;
uint32_t productFlashAt = 0;
uint8_t motorPwm = 0;

volatile uint32_t encoderPosition = 0;
uint32_t lastEncoderPosition = 0;
uint32_t lastRpmSample = 0;
float measuredRpm = 0.0f;
int lastRpmTenths = -1;
uint32_t lastRunningAdc = 0;

void countEncoder() {
  const bool a = digitalRead(ENCODER_A_PIN) == HIGH;
  const bool b = digitalRead(ENCODER_B_PIN) == HIGH;

  if (a == b) {
    ++encoderPosition;
  } else {
    --encoderPosition;
  }
}

uint32_t tickDistance(uint32_t end, uint32_t start) {
  const uint32_t difference = end - start;
  return difference <= 0x7FFFFFFFUL ? difference : uint32_t(0) - difference;
}

void sampleEncoder(uint32_t now) {
  const uint32_t elapsed = now - lastRpmSample;
  if (elapsed < RPM_SAMPLE_MS) {
    return;
  }

  const uint32_t position = encoderPosition;
  const uint32_t ticks = tickDistance(position, lastEncoderPosition);
  lastEncoderPosition = position;
  lastRpmSample = now;

  if (COUNTS_PER_OUTPUT_REV > 0.0f) {
    measuredRpm = ticks * 60000.0f / (COUNTS_PER_OUTPUT_REV * elapsed);
    lastRpmTenths = static_cast<int>(measuredRpm * 10.0f + 0.5f);
  }
}

void showLamp(Lamp next) {
  if (next == currentLamp) {
    return;
  }

  digitalWrite(GREEN_PIN, LOW);
  digitalWrite(RED_PIN, LOW);
  digitalWrite(YELLOW_PIN, LOW);

  if (next == Lamp::Green) {
    digitalWrite(GREEN_PIN, HIGH);
  } else if (next == Lamp::Red) {
    digitalWrite(RED_PIN, HIGH);
  }

  currentLamp = next;
}

void updateBuzzer(uint32_t now) {
  if (beepDuration != 0 && now - beepAt >= beepDuration) {
    beepDuration = 0;
  }
  digitalWrite(BUZZER_PIN, beepDuration != 0 ? LOW : HIGH);
}

void updateMotor(uint32_t adc) {
  constexpr uint32_t PWM_UPDATE_MS = 25;
  static uint32_t lastUpdate = 0;
  static float filteredAdc = 0.0f;

  if (!running || adc <= POT_DEAD_ZONE) {
    filteredAdc = 0.0f;
    if (motorPwm != 0) {
      motorPwm = 0;
      analogWrite(MOTOR_ENA_PIN, 0);
    }
    return;
  }

  const uint32_t now = millis();
  if (now - lastUpdate < PWM_UPDATE_MS) {
    return;
  }
  lastUpdate = now;

  filteredAdc += 0.20f * (static_cast<float>(adc) - filteredAdc);
  const float setting = filteredAdc / ADC_MAX;
  float pwm = setting * PWM_BASE_LIMIT;

  if (ENABLE_RPM_FEEDBACK && COUNTS_PER_OUTPUT_REV > 0.0f) {
    const float targetRpm = setting * MAX_TARGET_RPM;
    const float correction = KP_PWM_PER_RPM * (targetRpm - measuredRpm);
    pwm += constrain(correction, -MAX_PWM_CORRECTION, MAX_PWM_CORRECTION);
  }

  pwm = constrain(pwm, 0.0f, static_cast<float>(PWM_LIMIT));
  const uint8_t nextPwm = static_cast<uint8_t>(pwm + 0.5f);

  if (nextPwm != motorPwm) {
    motorPwm = nextPwm;
    analogWrite(MOTOR_ENA_PIN, motorPwm);
  }
}

void countProducts(uint32_t now) {
  const bool changed = objectSensor.update(now);
  if (!objectSensor.ready) {
    return;
  }

  if (!objectSensor.stablePressed) {
    sensorArmed = true;
  } else if (changed && sensorArmed) {
    ++productCount;
    sensorArmed = false;
    productFlashActive = true;
    productFlashAt = now;
  }
}

void updateLcd(uint32_t now) {
  const bool stopped = currentLamp == Lamp::Red;
  lcd.setActive(running || stopped, now);
  if (!running && !stopped) {
    return;
  }

  const uint32_t adc = lastRunningAdc;
  const int setting = (adc * 100UL + ADC_MAX / 2) / ADC_MAX;
  const int duty = (motorPwm * 100UL + PWM_MAX / 2) / PWM_MAX;
  const uint32_t ticks = tickDistance(encoderPosition, 0);
  lcd.update(now, stopped ? "DA DUNG" : "DANG CHAY",
             adc, setting, duty, ticks, lastRpmTenths, productCount, laser.reading());
}

void setup() {
  pinMode(MOTOR_ENA_PIN, OUTPUT);
  digitalWrite(MOTOR_ENA_PIN, LOW);
  pinMode(MOTOR_IN1_PIN, OUTPUT);
  pinMode(MOTOR_IN2_PIN, OUTPUT);
  digitalWrite(MOTOR_IN1_PIN, HIGH);
  digitalWrite(MOTOR_IN2_PIN, LOW);

  analogWriteResolution(8);
  analogWriteFrequency(1000);
  analogWrite(MOTOR_ENA_PIN, 0);

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, HIGH);

  pinMode(GREEN_PIN, OUTPUT);
  pinMode(RED_PIN, OUTPUT);
  pinMode(YELLOW_PIN, OUTPUT);
  digitalWrite(GREEN_PIN, LOW);
  digitalWrite(RED_PIN, LOW);
  digitalWrite(YELLOW_PIN, LOW);

  pinMode(POT_PIN, INPUT_ANALOG);
  analogReadResolution(12);
  pinMode(PC13, OUTPUT);
  digitalWrite(PC13, HIGH);

  lcd.begin();

  pinMode(ENCODER_A_PIN, INPUT_PULLUP);
  pinMode(ENCODER_B_PIN, INPUT_PULLUP);
  startStopButton.begin();
  resetButton.begin();
  objectSensor.begin();
  laser.begin();
}

void stopConveyor() {
  if (running) {
    detachInterrupt(digitalPinToInterrupt(ENCODER_A_PIN));
  }
  running = false;
  measuredRpm = 0.0f;
  laser.clearSamples();

  if (motorPwm != 0) {
    motorPwm = 0;
    analogWrite(MOTOR_ENA_PIN, 0);
  }
}

void loop() {
  const uint32_t now = millis();
  const bool startStopChanged = startStopButton.update(now);
  const bool resetPressed = resetButton.justPressed(now);
  const bool resetReleased = resetButton.ready &&
      !resetButton.stablePressed && !resetButton.lastReading;

  if (resetPressed) {
    stopConveyor();
    startStopArmed = false;
    encoderPosition = 0;
    productCount = 0;
    sensorArmed = false;
    lastEncoderPosition = 0;
    lastRpmSample = now;
    lastRpmTenths = -1;
    lastRunningAdc = 0;
    beepDuration = 0;
    showLamp(Lamp::Off);
    lcd.clearOnNextStart();
    laser.clearReading(now);
  } else if (startStopButton.ready && !startStopButton.stablePressed) {
    startStopArmed = resetReleased;

    if (running) {
      stopConveyor();
      showLamp(Lamp::Red);
      beepDuration = STOP_BEEP_MS;
      beepAt = now;
    }
  } else if (startStopChanged && startStopButton.stablePressed) {
    if (startStopArmed && resetReleased) {
      running = true;
      lastEncoderPosition = encoderPosition;
      lastRpmSample = now;
      lastRpmTenths = -1;
      attachInterrupt(digitalPinToInterrupt(ENCODER_A_PIN), countEncoder, CHANGE);
      sensorArmed = false;
      objectSensor.restart(now);
      laser.clearReading(now);
      showLamp(Lamp::Green);
      beepDuration = START_BEEP_MS;
      beepAt = now;
    }
    startStopArmed = false;
  }

  const uint32_t adc = running ? analogRead(POT_PIN) : 0;
  if (running) {
    lastRunningAdc = adc;
    sampleEncoder(now);
    countProducts(now);
  }
  updateMotor(adc);
  updateBuzzer(now);

  if (!running || now - productFlashAt >= PRODUCT_FLASH_MS) {
    productFlashActive = false;
  }
  digitalWrite(PC13, productFlashActive ? LOW : HIGH);

  updateLcd(now);
  laser.update(now, running);
}
