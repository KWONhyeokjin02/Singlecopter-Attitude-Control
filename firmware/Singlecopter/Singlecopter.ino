#include <Arduino.h>
#include <Wire.h>
#include <driver/mcpwm_prelude.h>
#include <driver/gpio.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

// Ground test. Servo order is assumed front, right, rear, left.
// Vane commands use calibrated neutral +/- travel. ESC has separate arming.
#include "Model.h"
#include "Calibration.h"
#include "FlightGate.h"
#include "LevelTrimCapture.h"
#include "singlecopter_controller.h"
SinglecopterState controllerState{};
sc::Parameters parameters;
constexpr SinglecopterLimits controlLimits{
    rollStickLimitDeg,
    pitchStickLimitDeg,
    yawStickLimitDps,
    static_cast<double>(totalServoTravelUs) / automaticServoTravelUs
};
HardwareSerial receiver(2);
Adafruit_MPU6050 imu;
uint8_t imuId = 0;
uint16_t channels[16];
uint32_t lastFrame, lastTick, lastPrint;
bool haveFrame = false, enabled = false, initialized = false;
bool invalidRcFrame = false, armSwitchInterrupted = false;
bool motorArmed = false;
float roll, pitch, bias[3];

uint32_t maxServoWriteUs[4]{};
uint32_t maxEscWriteUs = 0;
uint32_t maxCommandPrintUs = 0;
uint32_t maxStatusPrintUs = 0;

constexpr int pwmFrequencyHz = 50;
constexpr int servoStepUs = 10;
constexpr float individualServoTestUs = 100.0f;

enum class BenchStickMode { off, rollPitch, yaw };
mcpwm_cmpr_handle_t servoComparators[4]{};
uint32_t servoPulseUs[4]{};
mcpwm_cmpr_handle_t escComparator = nullptr;
mcpwm_gen_handle_t escGenerator = nullptr;
int lastEscPulseUs = 0;

bool createPwmTimer(int group, mcpwm_timer_handle_t& timer) {
  mcpwm_timer_config_t config{};
  config.group_id = group;
  config.clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT;
  config.resolution_hz = 1000000;
  config.period_ticks = 1000000 / pwmFrequencyHz;
  config.count_mode = MCPWM_TIMER_COUNT_MODE_UP;
  return mcpwm_new_timer(&config, &timer) == ESP_OK;
}

bool connectPwmOperator(int group, mcpwm_timer_handle_t timer, mcpwm_oper_handle_t& oper) {
  mcpwm_operator_config_t config{};
  config.group_id = group;
  return mcpwm_new_operator(&config, &oper) == ESP_OK &&
         mcpwm_operator_connect_timer(oper, timer) == ESP_OK;
}

bool configurePwmOutput(mcpwm_oper_handle_t oper, int gpio, uint32_t pulseUs,
                        mcpwm_cmpr_handle_t& comparator, mcpwm_gen_handle_t& generator) {
  mcpwm_comparator_config_t comparatorConfig{};
  comparatorConfig.flags.update_cmp_on_tez = true;
  if (mcpwm_new_comparator(oper, &comparatorConfig, &comparator) != ESP_OK ||
      mcpwm_comparator_set_compare_value(comparator, pulseUs) != ESP_OK) return false;

  mcpwm_generator_config_t generatorConfig{};
  generatorConfig.gen_gpio_num = gpio;
  return mcpwm_new_generator(oper, &generatorConfig, &generator) == ESP_OK &&
         mcpwm_generator_set_action_on_timer_event(generator, MCPWM_GEN_TIMER_EVENT_ACTION(
             MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH)) == ESP_OK &&
         mcpwm_generator_set_action_on_compare_event(generator, MCPWM_GEN_COMPARE_EVENT_ACTION(
             MCPWM_TIMER_DIRECTION_UP, comparator, MCPWM_GEN_ACTION_LOW)) == ESP_OK;
}

bool initializeEscPwm() {
  // The ESC uses the second MCPWM group. Servo timing stays on group 0.
  constexpr int group = 1;
  mcpwm_timer_handle_t timer = nullptr;
  mcpwm_oper_handle_t oper = nullptr;
  if (!createPwmTimer(group, timer) || !connectPwmOperator(group, timer, oper) ||
      !configurePwmOutput(oper, escPin, escMinUs, escComparator, escGenerator)) return false;
  if (mcpwm_timer_enable(timer) != ESP_OK ||
      mcpwm_timer_start_stop(timer, MCPWM_TIMER_START_NO_STOP) != ESP_OK) return false;
  lastEscPulseUs = escMinUs;
  return true;
}

bool writeEscPulse(int pulseUs) {
  if (lastEscPulseUs == pulseUs) return true;
  if (mcpwm_comparator_set_compare_value(escComparator, pulseUs) != ESP_OK) return false;
  lastEscPulseUs = pulseUs;
  return true;
}

bool initializeServoPwm() {
  constexpr int group = 0;
  mcpwm_timer_handle_t timer = nullptr;
  if (!createPwmTimer(group, timer)) return false;

  // An operator has two comparator/generator pairs. Both operators use the same timer.
  for (int pair = 0; pair < 2; ++pair) {
    mcpwm_oper_handle_t oper = nullptr;
    if (!connectPwmOperator(group, timer, oper)) return false;
    for (int slot = 0; slot < 2; ++slot) {
      const int i = 2 * pair + slot;
      mcpwm_gen_handle_t generator = nullptr;
      if (!configurePwmOutput(oper, pins[i], neutral[i], servoComparators[i], generator)) return false;
      servoPulseUs[i] = neutral[i];
    }
  }
  return mcpwm_timer_enable(timer) == ESP_OK &&
         mcpwm_timer_start_stop(timer, MCPWM_TIMER_START_NO_STOP) == ESP_OK;
}

bool writeServo(int index, float cmd) {
  // Quantize relative to each servo's neutral and stay inside its calibrated travel.
  const float offsetUs = travel[index] * constrain(cmd, -1.0f, 1.0f);
  const int limitSteps = abs(travel[index]) / servoStepUs;
  const int steps = constrain(static_cast<int>(lroundf(offsetUs / servoStepUs)), -limitSteps, limitSteps);
  const uint32_t us = neutral[index] + steps * servoStepUs;
  if (servoPulseUs[index] == us) return true;
  if (mcpwm_comparator_set_compare_value(servoComparators[index], us) != ESP_OK) return false;
  servoPulseUs[index] = us;
  return true;
}

// CRC는 종류 바이트와 페이로드에만 적용한다. 다항식은 CRSF 규격의 0xD5다.
uint8_t crsfCrc(const uint8_t* data, size_t count) {
  uint8_t crc = 0;
  for (size_t i = 0; i < count; ++i) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x80) ? (crc << 1) ^ 0xD5 : crc << 1;
    }
  }
  return crc;
}

// 22바이트에는 11비트 채널 16개가 들어 있다. 992가 중립 1500µs에 해당한다.
// 뒤 단계가 쓰는 µs 단위로 변환하고, 실제 제어에 쓰는 채널만 범위를 검사한다.
void acceptChannels(const uint8_t* payload) {
  uint16_t next[16];
  uint32_t bits = 0;
  unsigned availableBits = 0;
  size_t pos = 0;
  for (int ch = 0; ch < 16; ++ch) {
    while (availableBits < 11) {
      bits |= uint32_t(payload[pos++]) << availableBits;
      availableBits += 8;
    }
    const int raw = bits & 0x7FF;
    next[ch] = (raw * 5 + 4) / 8 + 880;
    bits >>= 11;
    availableBits -= 11;
  }
  for (int ch : rcChannel) {
    if (next[ch] < 900 || next[ch] > 2100) {
      invalidRcFrame = true;
      return;
    }
  }
  const int sw = next[escEnableChannel];
  if (sw < 900 || sw > 2100) {
    invalidRcFrame = true;
    return;
  }
  // Preserve a disarm frame even if a later frame in this batch has CH5 on.
  if (sw < escEnableMinUs) armSwitchInterrupted = true;
  memcpy(channels, next, sizeof(next));
  haveFrame = true;
  lastFrame = millis();
}

void readReceiver() {
  static uint8_t frame[64]; // 주소와 길이를 포함한 CRSF 프레임 최대 길이
  static size_t used = 0;
  static bool seekingChannels = true;
  // 이번 호출 시점까지 도착한 바이트만 처리해 제어 루프로 돌아간다.
  int pending = receiver.available();
  while (pending-- > 0) {
    const int incoming = receiver.read();
    if (incoming < 0) break;
    frame[used++] = uint8_t(incoming);
    while (used > 0) {
      size_t consume = 1;
      if (frame[0] == 0xC8) { // 비행제어기로 전달되는 프레임
        if (used < 2) break;
        const size_t length = frame[1]; // 종류 1 + 데이터 + CRC 1
        // 잡음 뒤에는 RC 형태의 헤더부터 찾는다. 깨진 데이터 속 가짜 길이에 대기하지 않는다.
        const bool plausible = !seekingChannels ||
            ((length == 24 || length == 25) && (used < 3 || frame[2] == 0x16));
        if (plausible && length >= 2 && length <= sizeof(frame) - 2) {
          const size_t total = length + 2;
          if (used < total) break;
          if (crsfCrc(frame + 2, length - 1) == frame[total - 1]) {
            // 기본 RC 프레임과 ELRS 상태 바이트가 한 개 추가된 형식을 수용한다.
            // 링크 통계나 텔레메트리가 와도 조종 입력 타임아웃은 갱신하지 않는다.
            if (frame[2] == 0x16 && (length == 24 || length == 25)) {
              acceptChannels(frame + 3);
            }
            consume = total;
            seekingChannels = false;
          }
        }
      }
      // 길이 또는 CRC가 틀리면 한 바이트만 버려 다음 정상 프레임을 다시 찾는다.
      if (consume == 1) seekingChannels = true;
      used -= consume;
      memmove(frame, frame + consume, used);
    }
  }
}

// 실측 최저·중립·최고값으로 롤/피치/요는 -1~1, 스로틀은 0~1로 환산한다.
float stick(int i) {
  const float raw = channels[rcChannel[i]];
  if (i == 2) return sc::clip((raw-rcMin[i])/(rcMax[i]-rcMin[i]),0,1);
  const float span = raw >= rcMid[i] ? rcMax[i]-rcMid[i] : rcMid[i]-rcMin[i];
  return sc::clip((raw-rcMid[i])/span);
}

// 벤치에서 실측한 0x72 모듈은 진단 스케치와 같은 레지스터 설정을 사용한다.
bool readImuRegisters(uint8_t reg, uint8_t* data, size_t count) {
  Wire.beginTransmission(0x68);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(uint8_t(0x68), count) != count)
    return false;
  for (size_t i = 0; i < count; ++i) data[i] = uint8_t(Wire.read());
  return true;
}

bool setImuRegister(uint8_t reg, uint8_t value, uint8_t mask) {
  Wire.beginTransmission(0x68);
  Wire.write(reg);
  Wire.write(value);
  if (Wire.endTransmission() != 0) return false;
  delay(20);
  uint8_t actual = 0;
  return readImuRegisters(reg, &actual, 1) && (actual & mask) == (value & mask);
}

bool initializeImu() {
  if (!readImuRegisters(0x75, &imuId, 1)) return false;
  Serial.printf("IMU_ID=0x%02X\n", unsigned(imuId));
  if (imuId == 0x72) {
    return setImuRegister(0x6B, 0x01, 0x47) && // Sleep 해제
           setImuRegister(0x1A, 0x03, 0x07) && // 디지털 필터
           setImuRegister(0x1B, 0x00, 0x18) && // 자이로 범위 설정
           setImuRegister(0x1C, 0x00, 0x18);   // 가속도 범위 설정
  }
  if (imuId != 0x68 || !imu.begin(0x68, &Wire)) return false;
  imu.setAccelerometerRange(MPU6050_RANGE_2_G);
  imu.setGyroRange(MPU6050_RANGE_250_DEG);
  imu.setFilterBandwidth(MPU6050_BAND_44_HZ);
  return true;
}

// Check the complete transaction. Some high-level drivers report cached data
// after an I2C failure. Read all six axes in one burst.
bool readAxes(float *acc, float *gyro) {
  uint8_t bytes[14];
  if (!readImuRegisters(0x3B, bytes, sizeof(bytes))) return false;
  int16_t raw[7];
  for (int i = 0; i < 7; ++i) {
    const int value = (int(bytes[2*i]) << 8) | bytes[2*i+1];
    raw[i] = value < 32768 ? value : value - 65536;
  }
  for (int i = 0; i < 3; ++i) {
    const int axis = abs(bodyAxis[i])-1;
    const int sign = bodyAxis[i] > 0 ? 1 : -1;
    // Z축만 +Z / -Z 정지 측정으로 보정했다. X/Y에는 기본 감도를 사용한다.
    const float accelG = (imuId == 0x72 && axis == 2)
        ? (raw[axis] - imu72ZBiasCounts) / imu72ZCountsPerG
        : raw[axis] / 16384.0f;
    acc[i] = sign * (accelG - accelerometerBiasG[axis]);
    gyro[i] = sign*raw[axis+4]/131.0f;
  }
  return true;
}

void setup() {
  Serial.setTxBufferSize(512);
  Serial.begin(115200);
  parameters.stickScale = {rollStickLimitDeg, pitchStickLimitDeg, yawStickLimitDps};
  for (int i = 0; i < 4; ++i) {
    if (pins[i] == escPin || rcChannel[i] == escEnableChannel) {
      Serial.println("ESC must use its own GPIO and RC enable channel");
      return;
    }
  }
  if (!initializeEscPwm()) {
    Serial.println("ESC PWM setup failed; disconnect ESC power");
    return;
  }
  bool seenAxis[3] = {};
  for (int axis : bodyAxis) {
    const int n = abs(axis);
    if (n < 1 || n > 3 || seenAxis[n-1]) { Serial.println("Invalid bodyAxis"); return; }
    seenAxis[n-1] = true;
  }
  for (int i=0;i<4;++i) {
    if (rcChannel[i] < 0 || rcChannel[i] >= 16 || rcMin[i] >= rcMid[i] || rcMid[i] >= rcMax[i]) {
      Serial.println("Invalid RC calibration"); return;
    }
  }
  if (!Wire.begin(21, 22, 100000)) { Serial.println("I2C setup failed"); return; }
  Wire.setTimeOut(20);
  if (!initializeImu()) { Serial.println("IMU ID or register check failed; reset"); return; }
  Serial.println("BENCH: servo and RC test, motor output held at minimum");
  float a[3], g[3];
  // 기체를 멈춰 둔 상태에서 자이로 영점 오차를 추정한다.
  for (int sample = 0; sample < 400; ++sample) {
    if (!readAxes(a,g)) { Serial.println("IMU calibration failed; reset"); return; }
    for (int axis = 0; axis < 3; ++axis) bias[axis] += g[axis] / 400;
    delay(5);
  }
  roll = atan2f(a[1], a[2]) * RAD_TO_DEG;
  pitch = atan2f(-a[0], hypotf(a[1], a[2])) * RAD_TO_DEG;
  if (!initializeServoPwm()) {
    Serial.println("MCPWM servo setup failed; reset");
    return;
  }
  Serial.printf("SINGLECOPTER | PID TEAM | ARM LEVEL | ESC MCPWM | CH5 arm / s attitude test / x stop | VANE=1000-2000us AUTO=300us | 1=GPIO%d 2=GPIO%d 3=GPIO%d 4=GPIO%d\n",
                pins[0], pins[1], pins[2], pins[3]);
  // 자이로 보정이 끝난 뒤 UART2를 연다. 보정 중 쌓인 과거 스틱값을 피한다.
  // RP4M TX → GPIO16(RX2), RP4M RX ← GPIO17(TX2). 현재는 채널 수신만 사용한다.
  receiver.begin(420000, SERIAL_8N1, 16, 17);
  initialized = true;
  lastTick = micros();
}

// 어느 출력에서든 쓰기가 실패하면 모터 허용을 잠그고 정상 서보에는 중립을 보낸다.
void stopOnPwmFault() {
  motorArmed = false;
  enabled = false;
  initialized = false;
  if (!writeEscPulse(escMinUs) &&
      mcpwm_generator_set_force_level(escGenerator, 0, true) != ESP_OK) {
    const auto gpio = static_cast<gpio_num_t>(escPin);
    gpio_reset_pin(gpio);
    gpio_set_direction(gpio, GPIO_MODE_OUTPUT);
    gpio_set_level(gpio, 0);
  }
  for (int i = 0; i < 4; ++i) writeServo(i, 0);
  Serial.println("PWM write failed; disconnect ESC power and reset");
}

void loop() {
  if (!initialized) { delay(1000); Serial.println("SETUP FAILED: check calibration, IMU and PWM, then reset"); return; }
  static uint32_t maxRxUs = 0, maxImuUs = 0, maxPwmUs = 0;
  static uint32_t maxDtUs = 0, maxWorkUs = 0, escPwmMaxUs = 0;
  const uint32_t rxStart = micros();
  readReceiver();
  const uint32_t now = micros();
  const uint32_t rxUs = now - rxStart;
  if (rxUs > maxRxUs) maxRxUs = rxUs;
  uint32_t elapsed = now - lastTick;
  if (elapsed < 5000) return;
  lastTick = now;
  if (elapsed > maxDtUs) maxDtUs = elapsed;
  float a[3], g[3];
  const bool sensorOK = readAxes(a,g);
  const uint32_t imuUs = micros() - now;
  if (imuUs > maxImuUs) maxImuUs = imuUs;
  // 새 채널 프레임이 100ms 동안 없으면 수신 상태를 해제한다.
  if (millis() - lastFrame >= 100) haveFrame = false;
  const bool rcOK = haveFrame && !invalidRcFrame;
  invalidRcFrame = false;
  const bool ready = sensorOK && rcOK && elapsed < 30000;
  const int enableSwitchUs = channels[escEnableChannel];
  sc::ArmSwitch armSwitch = sc::ArmSwitch::invalid;
  if (rcOK && enableSwitchUs <= escEnableOffMaxUs) armSwitch = sc::ArmSwitch::off;
  if (rcOK && enableSwitchUs >= escEnableMinUs) armSwitch = sc::ArmSwitch::on;
  const float throttle = rcOK ? stick(2) : 0.0f;
  const bool throttleLow = throttle <= escArmMaxThrottle;
  static sc::FlightGate flightGate;
  static sc::LevelTrimCapture levelCapture;
  static sc::LevelAngles activeLevelTrim{levelTrimDeg[0], levelTrimDeg[1]};
  static bool flightArmed = false;
  constexpr uint32_t servoTestDurationMs = 3000;
  static int servoTestIndex = -1;
  static BenchStickMode benchStickMode = BenchStickMode::off;
  static uint32_t servoTestStartMs = 0;
  const bool servoTestAllowed = ready && armSwitch == sc::ArmSwitch::off && throttleLow;
  if (!servoTestAllowed) benchStickMode = BenchStickMode::off;
  if (!servoTestAllowed || millis() - servoTestStartMs >= servoTestDurationMs) {
    servoTestIndex = -1;
  }

  const bool attitudeTestStopped = !servoTestAllowed && enabled;
  if (attitudeTestStopped) {
    enabled = false;
    Serial.printf("ACTIVE stopped IMU=%d RC=%d DT_US=%lu\n",
                  sensorOK, rcOK, static_cast<unsigned long>(elapsed));
  }

  // s는 지상 자세 제어 시험, x는 전체 정지다. 같은 주기에는 x가 우선이다.
  bool startRequested = false;
  bool stopRequested = false;
  bool motorArmRequested = false;
  int servoTestRequested = -1;
  BenchStickMode requestedStickMode = BenchStickMode::off;
  while (Serial.available()) {
    const char key = Serial.read();
    if (key == 'x') stopRequested = true;
    if (key == 's' || key == 'S') startRequested = true;
    if (key == 'm') motorArmRequested = true;
    if (key == 'b') requestedStickMode = BenchStickMode::rollPitch;
    if (key == 'y') requestedStickMode = BenchStickMode::yaw;
    if (key >= '1' && key <= '4') servoTestRequested = key - '1';
  }
  if (stopRequested) {
    enabled = false;
    motorArmed = false;
    servoTestIndex = -1;
    benchStickMode = BenchStickMode::off;
    Serial.println("CMD x received | ACTIVE=0 RC_DIRECT=0 YAW_TEST=0");
  } else if (startRequested) {
    benchStickMode = BenchStickMode::off;
    servoTestIndex = -1;
    if (servoTestAllowed && !enabled) {
      for (auto& peak : maxServoWriteUs) peak = 0;
      maxEscWriteUs = maxCommandPrintUs = maxStatusPrintUs = 0;
    }
    enabled = servoTestAllowed;
    const uint32_t printStart = micros();
    Serial.printf("CMD s received | %s | IMU=%d RC=%d DT_US=%lu\n",
                  enabled ? "ACTIVE=1" : "DENIED (throttle low, CH5 off)",
                  sensorOK, rcOK, static_cast<unsigned long>(elapsed));
    const uint32_t printUs = micros() - printStart;
    if (enabled && printUs > maxCommandPrintUs) maxCommandPrintUs = printUs;
  } else if (motorArmRequested) {
    Serial.println("Flight arm switch: CH5. See ARM_OK, ESC_REQ and MOTOR in status.");
  } else if (requestedStickMode != BenchStickMode::off) {
    if (servoTestAllowed && !enabled) {
      servoTestIndex = -1;
      benchStickMode = requestedStickMode;
      if (benchStickMode == BenchStickMode::yaw) {
        Serial.println("YAW TEST ready: rudder CH4");
      } else {
        Serial.println("RC DIRECT ready: roll CH2 reversed, pitch CH1");
      }
    } else {
      Serial.println("STICK TEST denied: use x, throttle low, CH5 off, IMU=1 RC=1");
    }
  } else if (servoTestRequested >= 0 && benchStickMode == BenchStickMode::off) {
    if (servoTestAllowed && !enabled) {
      servoTestIndex = servoTestRequested;
      servoTestStartMs = millis();
    } else {
      Serial.println("PIN TEST denied: use x, throttle low, CH5 off, IMU=1 RC=1");
    }
  }

  // 상보 필터로 자이로의 빠른 변화와 가속도계의 기울기 추정을 합친다.
  if (sensorOK) {
    for (int i = 0; i < 3; ++i) g[i] -= bias[i];
    float dt = elapsed * 1e-6f;
    float weight = elapsed < 30000 ? 0.25f / (0.25f + dt) : 0;
    roll = weight * (roll + g[0]*dt) + (1-weight)*atan2f(a[1],a[2])*RAD_TO_DEG;
    pitch = weight * (pitch + g[1]*dt) + (1-weight)*atan2f(-a[0],hypotf(a[1],a[2]))*RAD_TO_DEG;
  }

  const bool flightModeAllowed = !enabled && benchStickMode == BenchStickMode::off &&
                                 servoTestIndex < 0 && !startRequested && !stopRequested;
  // Collect the recent pose while disarmed, then freeze it on the CH5 rising edge.
  const sc::LevelAngles angle{roll, pitch};
  bool stillNearLevel = false;
  if (ready && flightModeAllowed && throttleLow) {
    const float gyroSquared = g[0]*g[0] + g[1]*g[1] + g[2]*g[2];
    const float accelSquared = a[0]*a[0] + a[1]*a[1] + a[2]*a[2];
    stillNearLevel = fabsf(roll - levelTrimDeg[0]) <= armLevelMaxTiltDeg &&
                     fabsf(pitch - levelTrimDeg[1]) <= armLevelMaxTiltDeg &&
                     gyroSquared <= armLevelMaxRateDps * armLevelMaxRateDps &&
                     accelSquared >= 0.9f * 0.9f && accelSquared <= 1.1f * 1.1f;
  }
  if (armSwitch == sc::ArmSwitch::off) {
    if (stillNearLevel) levelCapture.observe(angle);
    else levelCapture.reset();
  }
  const bool levelReady = stillNearLevel && levelCapture.readyFor(angle);
  const bool wasFlightArmed = flightArmed;
  flightArmed = flightGate.update(ready && flightModeAllowed && (wasFlightArmed || levelReady),
                                 armSwitch, throttleLow, armSwitchInterrupted);
  armSwitchInterrupted = false;
  const bool capturedLevel = flightArmed && !wasFlightArmed;
  if (capturedLevel) {
    activeLevelTrim = levelCapture.mean();
    singlecopter_reset(&controllerState);
  }
  if (armSwitch != sc::ArmSwitch::off) levelCapture.reset();
  const int escRequestedUs = sc::throttlePulseUs(flightArmed, throttle, escArmMaxThrottle,
                                                escMinUs, escMaxUs);
  const bool wasMotorArmed = motorArmed;
  motorArmed = flightEscOutputEnabled && flightArmed;
  const int escPulseUs = motorArmed ? escRequestedUs : escMinUs;
  const uint32_t escStart = micros();
  if (!writeEscPulse(escPulseUs)) {
    stopOnPwmFault();
    return;
  }
  const uint32_t escWriteUs = micros() - escStart;
  if (escWriteUs > escPwmMaxUs) escPwmMaxUs = escWriteUs;
  if ((enabled || flightArmed) && escWriteUs > maxEscWriteUs) maxEscWriteUs = escWriteUs;
  const float rollFeedbackDeg = rollFeedbackSign * (roll - activeLevelTrim.roll);
  const float pitchFeedbackDeg = pitchFeedbackSign * (pitch - activeLevelTrim.pitch);
  const float yawFeedbackDps = sensorOK ? yawFeedbackSign * g[2] : NAN;
  sc::Vanes cmd{};
  sc::Reference ref{};
  if (enabled || flightArmed) {
    ref = sc::rcCommand(parameters, {-stick(0), stick(1), throttle, -stick(3)});
    SinglecopterInput input{};
    input.roll_reference_deg = ref.axis[0];
    input.roll_deg = rollFeedbackDeg;
    input.roll_rate_dps = rollFeedbackSign * g[0];
    input.pitch_reference_deg = ref.axis[1];
    input.pitch_deg = pitchFeedbackDeg;
    input.pitch_rate_dps = pitchFeedbackSign * g[1];
    input.yaw_rate_reference_dps = ref.axis[2];
    input.yaw_rate_dps = yawFeedbackDps;

    const SinglecopterOutput output = singlecopter_step(&controllerState, &input, &controlLimits);
    cmd = {output.front, output.right, output.rear, output.left};
  } else {
    singlecopter_reset(&controllerState);
  }
  if (benchStickMode == BenchStickMode::rollPitch) {
    cmd = sc::mix({-stick(0), -stick(1), 0.0});
  } else if (benchStickMode == BenchStickMode::yaw) {
    cmd = sc::mix({0.0, 0.0, -stick(3)});
  }
  if (!enabled && benchStickMode == BenchStickMode::off && servoTestIndex >= 0) {
    const float configuredTravelUs = static_cast<float>(abs(travel[servoTestIndex]));
    cmd[servoTestIndex] = individualServoTestUs / max(individualServoTestUs, configuredTravelUs);
  }
  const uint32_t servosStart = micros();
  for (int i = 0; i < 4; ++i) {
    const uint32_t pinStart = micros();
    const bool ok = writeServo(i, static_cast<float>(cmd[i]));
    const uint32_t pinUs = micros() - pinStart;
    if (enabled && pinUs > maxServoWriteUs[i]) maxServoWriteUs[i] = pinUs;
    if (!ok) {
      stopOnPwmFault();
      return;
    }
  }
  const uint32_t workEnd = micros();
  const uint32_t pwmUs = workEnd - servosStart + escWriteUs;
  if (pwmUs > maxPwmUs) maxPwmUs = pwmUs;
  const uint32_t workUs = workEnd - now;
  if (workUs > maxWorkUs) maxWorkUs = workUs;
  if (capturedLevel) {
    Serial.printf("ARM LEVEL saved roll=%.2f pitch=%.2f\n", activeLevelTrim.roll, activeLevelTrim.pitch);
  }
  if (wasMotorArmed && !motorArmed) {
    Serial.printf("DISARM IMU=%d RC=%d DT_US=%lu CH5=%d\n",
                  sensorOK, rcOK, static_cast<unsigned long>(elapsed), enableSwitchUs);
  }
  if (attitudeTestStopped) {
    Serial.print("TIMING_US");
    for (int i = 0; i < 4; ++i)
      Serial.printf(" GPIO%d=%lu", pins[i], static_cast<unsigned long>(maxServoWriteUs[i]));
    Serial.printf(" ESC=%lu CMD_LOG=%lu STATUS_LOG=%lu RX_MAX=%lu IMU_MAX=%lu WORK_MAX=%lu\n",
                  static_cast<unsigned long>(maxEscWriteUs),
                  static_cast<unsigned long>(maxCommandPrintUs),
                  static_cast<unsigned long>(maxStatusPrintUs),
                  static_cast<unsigned long>(maxRxUs),
                  static_cast<unsigned long>(maxImuUs),
                  static_cast<unsigned long>(maxWorkUs));
  }
  if (millis() - lastPrint >= 500) {
    lastPrint = millis();
    const uint32_t statusPrintStart = micros();
    // Report the last values accepted by MCPWM. This does not sample the GPIO waveform.
    const float yawRate = sensorOK ? g[2] : NAN;
    Serial.printf("IMU=%d RC=%d ACTIVE=%d ARM_OK=%d MOTOR=%d ESC_REQ=%d ESC_US=%d "
                  "LVL_READY=%d TRIM=%.2f,%.2f RC_DIRECT=%d YAW_TEST=%d REF=%.1f,%.1f,%.1f "
                  "roll=%.1f pitch=%.1f RP_FB=%.1f,%.1f YAW_DPS=%.1f YAW_FB_DPS=%.1f CH=%u,%u,%u,%u "
                  "VANE_US=%lu,%lu,%lu,%lu DT_MAX=%lu PWM_MAX=%lu ESC_PWM_MAX=%lu\n",
      sensorOK, rcOK, enabled || flightArmed, flightArmed, motorArmed, escRequestedUs, escPulseUs,
      flightArmed || levelReady, activeLevelTrim.roll, activeLevelTrim.pitch,
      benchStickMode == BenchStickMode::rollPitch, benchStickMode == BenchStickMode::yaw,
      ref.axis[0], ref.axis[1], ref.axis[2], roll, pitch, rollFeedbackDeg, pitchFeedbackDeg,
      yawRate, yawFeedbackDps,
      unsigned(channels[0]), unsigned(channels[1]), unsigned(channels[2]), unsigned(channels[3]),
      static_cast<unsigned long>(servoPulseUs[0]), static_cast<unsigned long>(servoPulseUs[1]),
      static_cast<unsigned long>(servoPulseUs[2]), static_cast<unsigned long>(servoPulseUs[3]),
      static_cast<unsigned long>(maxDtUs), static_cast<unsigned long>(maxPwmUs),
      static_cast<unsigned long>(escPwmMaxUs));
    const uint32_t statusPrintUs = micros() - statusPrintStart;
    if (enabled && statusPrintUs > maxStatusPrintUs) maxStatusPrintUs = statusPrintUs;
    maxDtUs = maxRxUs = maxImuUs = maxPwmUs = maxWorkUs = escPwmMaxUs = 0;
  }
}
