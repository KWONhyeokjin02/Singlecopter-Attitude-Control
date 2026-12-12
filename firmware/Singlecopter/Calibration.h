#pragma once
// 기체 앞·오른쪽·뒤·왼쪽 순서. 실제 장착 방향이 반대면 travel의 부호를 바꾼다.
const int pins[] = {26, 25, 32, 27};
const int neutral[] = {1500, 1500, 1500, 1500};
constexpr int automaticServoTravelUs = 300;
constexpr int totalServoTravelUs = 500;
const int travel[] = {totalServoTravelUs, totalServoTravelUs,
                      totalServoTravelUs, totalServoTravelUs};
static_assert(automaticServoTravelUs > 0 && automaticServoTravelUs <= totalServoTravelUs,
              "Invalid servo travel limits");
// RC transmitter channel indices (zero based): roll, pitch, throttle, yaw.
const int rcChannel[] = {1,0,2,3};  // CH2 roll, CH1 pitch, CH3 throttle, CH4 yaw
const int rcMin[] = {1245,1245,1000,1245};
const int rcMid[] = {1495,1495,1500,1495};
const int rcMax[] = {1745,1745,2000,1745};
// Full-stick targets. The stabilized controller computes the vane pulse widths.
constexpr double rollStickLimitDeg = 25.0;
constexpr double pitchStickLimitDeg = 50.0 / 3.0;
constexpr double yawStickLimitDps = 100.0;
// Align measured attitude and rates with the positive vane-command direction of each axis.
constexpr int rollFeedbackSign = -1;
constexpr int pitchFeedbackSign = -1;
constexpr int yawFeedbackSign = -1;
static_assert(rollFeedbackSign * rollFeedbackSign == 1 &&
              pitchFeedbackSign * pitchFeedbackSign == 1 &&
              yawFeedbackSign * yawFeedbackSign == 1, "Invalid attitude feedback sign");

// Signed sensor axis for each body axis. Use a right-handed mapping.
const int bodyAxis[] = {1,2,3};
const float levelTrimDeg[] = {0,0}; // baseline on a level jig, before arm-time trim.
constexpr float armLevelMaxTiltDeg = 5.0f;
constexpr float armLevelMaxRateDps = 3.0f;
const float accelerometerBiasG[] = {0,0,0}; // sensor axes

// Set false to repeat a ground test with the ESC signal fixed at its minimum.
constexpr bool flightEscOutputEnabled = true;
// ESC pulse endpoints are provisional until measured for the actual ESC.
constexpr int escPin = 33;
constexpr int escMinUs = 1000;
constexpr int escMaxUs = 2000;
// CRSF 채널은 0부터 센다. 기본 모터 허용 스위치는 CH5다.
constexpr int escEnableChannel = 4; // CH5
constexpr int escEnableOffMaxUs = 1300;
constexpr int escEnableMinUs = 1700;
constexpr float escArmMaxThrottle = 0.03f;
static_assert(escMinUs < escMaxUs && escMaxUs <= 2500, "Invalid ESC pulse range");
static_assert(escEnableChannel >= 0 && escEnableChannel < 16 &&
              escEnableOffMaxUs < 1500 && escEnableMinUs > 1500 && escEnableMinUs <= 2000,
              "Invalid ESC enable switch settings");

// 0x72 센서 Z축의 임시 보정. +Z 평균 18304, -Z 평균 -14984에서 계산했다.
constexpr float imu72ZBiasCounts = 1660.0f;
constexpr float imu72ZCountsPerG = 16644.0f;
