#include <Wire.h>
#include <math.h>

// Pins matching your Wokwi circuit
constexpr int SDA_PIN = 21;
constexpr int SCL_PIN = 22;
constexpr int LED_PIN = 18;

// MPU6050 I2C address and registers
constexpr uint8_t MPU6050_ADDR = 0x68;
constexpr uint8_t REG_PWR_MGMT_1 = 0x6B;
constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;

// Timer tick = 50 ms -> Fast task = 100 ms (2 ticks), Slow task = 1000 ms (20 ticks)
constexpr uint32_t TIMER_TICK_MS = 50;
constexpr uint32_t FAST_TASK_TICKS = 2;    // 100 ms
constexpr uint32_t SLOW_TASK_TICKS = 20;   // 1000 ms
constexpr float TILT_THRESHOLD_DEG = 25.0f;

hw_timer_t *sampleTimer = nullptr;
portMUX_TYPE timerMux = portMUX_INITIALIZER_UNLOCKED;

volatile bool timerTickFlag = false;
volatile uint32_t isrTickCount = 0;

bool mpuReady = false;
uint32_t fastTicks = 0;
uint32_t slowTicks = 0;
uint32_t sensorReads = 0;

float latestTiltDeg = 0.0f;
bool ledState = false;

void ARDUINO_ISR_ATTR onSampleTimer() {
  portENTER_CRITICAL_ISR(&timerMux);
  isrTickCount++;
  timerTickFlag = true;
  portEXIT_CRITICAL_ISR(&timerMux);
}

void writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

bool readAccelRaw(int16_t &ax, int16_t &ay, int16_t &az) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(REG_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  size_t requested = Wire.requestFrom(MPU6050_ADDR, static_cast<size_t>(6), true);
  if (requested != 6) {
    return false;
  }

  ax = static_cast<int16_t>((Wire.read() << 8) | Wire.read());
  ay = static_cast<int16_t>((Wire.read() << 8) | Wire.read());
  az = static_cast<int16_t>((Wire.read() << 8) | Wire.read());
  return true;
}

void runFastSensorAndLedTask() {
  if (!mpuReady) {
    ledState = false;
    digitalWrite(LED_PIN, LOW);
    return;
  }

  int16_t rawAx = 0, rawAy = 0, rawAz = 0;
  if (!readAccelRaw(rawAx, rawAy, rawAz)) {
    return;
  }

  constexpr float ACCEL_SCALE_G = 16384.0f;
  float axG = rawAx / ACCEL_SCALE_G;
  float ayG = rawAy / ACCEL_SCALE_G;
  float azG = rawAz / ACCEL_SCALE_G;

  latestTiltDeg = atan2(axG, sqrt(ayG * ayG + azG * azG)) * 180.0f / PI;
  ledState = (fabs(latestTiltDeg) >= TILT_THRESHOLD_DEG);
  digitalWrite(LED_PIN, ledState ? HIGH : LOW);
  sensorReads++;
}

void runSlowSerialLogTask(uint32_t totalTicks) {
  Serial.print("Ticks: ");
  Serial.print(totalTicks);
  Serial.print(" | Reads: ");
  Serial.print(sensorReads);
  Serial.print(" | Tilt: ");
  Serial.print(latestTiltDeg, 1);
  Serial.print(" deg | LED: ");
  Serial.println(ledState ? "ON" : "OFF");
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  Wire.begin(SDA_PIN, SCL_PIN);
  writeRegister(REG_PWR_MGMT_1, 0x00);

  Wire.beginTransmission(MPU6050_ADDR);
  mpuReady = (Wire.endTransmission() == 0);

  // Configure 1 MHz timer (1 us per tick) with 50,000 us (50 ms) auto-reload alarm
  #if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    sampleTimer = timerBegin(1000000);
    timerAttachInterrupt(sampleTimer, &onSampleTimer);
    timerAlarm(sampleTimer, TIMER_TICK_MS * 1000ULL, true, 0);
  #else
    sampleTimer = timerBegin(0, 80, true);
    timerAttachInterrupt(sampleTimer, &onSampleTimer, true);
    timerAlarmWrite(sampleTimer, TIMER_TICK_MS * 1000ULL, true);
    timerAlarmEnable(sampleTimer);
  #endif
}

void loop() {
  bool shouldProcess = false;
  uint32_t totalTicksSnapshot = 0;

  portENTER_CRITICAL(&timerMux);
  if (timerTickFlag) {
    timerTickFlag = false;
    shouldProcess = true;
    totalTicksSnapshot = isrTickCount;
  }
  portEXIT_CRITICAL(&timerMux);

  if (!shouldProcess) {
    return;
  }

  fastTicks++;
  slowTicks++;

  if (fastTicks >= FAST_TASK_TICKS) {
    fastTicks = 0;
    runFastSensorAndLedTask();
  }

  if (slowTicks >= SLOW_TASK_TICKS) {
    slowTicks = 0;
    runSlowSerialLogTask(totalTicksSnapshot);
  }
}
