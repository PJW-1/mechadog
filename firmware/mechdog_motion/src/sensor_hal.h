// WBS 4.1.4: acquisition-only HAL for the MechDog body sensors.
#ifndef MECHADOG_SENSOR_HAL_H
#define MECHADOG_SENSOR_HAL_H

#include <stdint.h>

#include "motion_hal.h"  // Read the actuator default as well as build overrides.
#include "sensor_timing_stats.h"

#ifndef MECHADOG_ENABLE_SENSORS
#define MECHADOG_ENABLE_SENSORS 0
#endif

// I2C port 0 (Wire, SDA22/SCL23) belongs to this HAL's task, in actuator builds
// too. The vendor library wraps the same port as `IIC1` (TwoWire(0), same pins)
// but touches it only in MechDog::homeostasis(), UltrasoundSonar and MP3Sensor.
// MotionHal calls only MechDog_init() and move(), which use no I2C (vendor
// sources 2024-08 and the precompiled kinematics library, checked 2026-09-12).
// Never call those vendor I2C features from firmware sources; a future I2C
// device must share this HAL's bus instead. tests/test_firmware_vendor_boundary.py
// enforces the boundary.

// Core 0 is the unchanged reference. Core 1 is an opt-in A/B candidate only.
#ifndef MECHADOG_SENSOR_CORE
#define MECHADOG_SENSOR_CORE 0
#endif
#if MECHADOG_SENSOR_CORE != 0 && MECHADOG_SENSOR_CORE != 1
#error "MECHADOG_SENSOR_CORE must be 0 (reference) or 1 (A/B candidate)"
#endif

namespace mechadog {
constexpr uint32_t kSensorMaxAgeMs = 200;

enum class SensorError : uint8_t {
  None,
  Disabled,
  Starting,
  TaskCreationFailed,
  SnapshotBusy,
  BusInitFailed,
  WrongIdentity,
  ConfigurationFailed,
  Calibrating,
  ReadFailed,
  InvalidReading,
  TimingFault,
  Stale,
};

const char* sensor_error_name(SensorError error);

// ADC characterization is distinct from validating the complete battery
// measurement against an external meter, including the board's resistor divider.
enum class BatteryAdcCalibration : uint8_t {
  Unavailable,
  EfuseTwoPoint,
  EfuseVref,
  DefaultVref,
};

const char* battery_adc_calibration_name(BatteryAdcCalibration source);

enum class SensorTimingFaultReason : uint8_t {
  None,
  WakeLate,
  CycleElapsed,
  ScheduledElapsed,
};

const char* sensor_timing_fault_reason_name(SensorTimingFaultReason reason);

constexpr uint8_t kSensorTimingStageImuFilter = 1;
constexpr uint8_t kSensorTimingStageSonar = 2;
constexpr uint8_t kSensorTimingStageAdc = 4;

struct SensorTimingFault {
  SensorTimingFaultReason reason = SensorTimingFaultReason::None;
  uint32_t fault_tick_ms = 0;  // FreeRTOS tick time, converted to milliseconds.
  uint32_t wake_late_ms = 0;   // Lateness at the start of the faulting cycle.
  uint32_t cycle_elapsed_ms = 0;
  // Wall time includes preemption and driver waits; it does not identify a
  // hardware fault or distinguish I2C waiting from CPU scheduling delays.
  uint64_t imu_filter_us = 0;
  uint64_t sonar_us = 0;
  uint64_t adc_us = 0;
  // Unset means not measured before the fault decision, rather than zero cost.
  uint8_t stages_measured_mask = 0;
};

struct SensorSnapshot {
  // A numeric default is never evidence of a measurement. Check each valid bit.
  bool task_started = false;
  bool imu_valid = false;
  bool dist_valid = false;
  bool batt_valid = false;
  float pitch = 0.0f;  // Vendor sensor axes, degrees; body-axis verification pending.
  float roll = 0.0f;
  float yaw = 0.0f;  // [0, 360); filter-relative orientation, not magnetic heading.
  float accel_g[3] = {};
  float gyro_dps[3] = {};
  float dist_cm = 0.0f;
  float batt_v = 0.0f;
  uint16_t battery_raw = 0;
  uint32_t battery_adc_mv = 0;  // GPIO34 voltage from the same raw sample.
  BatteryAdcCalibration battery_adc_calibration = BatteryAdcCalibration::Unavailable;
  bool axes_verified = false;
  bool battery_calibrated = false;  // External meter verification is still pending.
  bool yaw_relative = true;
  uint32_t imu_age_ms = UINT32_MAX;
  uint32_t dist_age_ms = UINT32_MAX;
  uint32_t batt_age_ms = UINT32_MAX;
  SensorError imu_error = SensorError::Disabled;
  SensorError dist_error = SensorError::Disabled;
  SensorError batt_error = SensorError::Disabled;
  SensorTimingFault timing_fault;  // First timing fault only; retained until reboot.

  // Acquisition validity is separate from body-axis and voltage calibration.
  bool all_valid() const { return imu_valid && dist_valid && batt_valid; }
};

// IIC1(Wire) 시퀀스 소유권을 센서 태스크와 공유하는 잠금. OTA 라이브 진단처럼
// 센서 태스크 밖에서 같은 버스를 건드리는 코드는 잠긴 구간 안에서만 Wire 를
// 쓴다. write+read 쌍이 다른 태스크에 의해 쪼개지지 않는다.
// 뮤텍스가 없거나(센서 비활성 빌드, 태스크 미시작) 버스 경쟁자가 없으면
// lock 은 곧바로 true 를 돌려준다.
bool lockI2cBus(uint32_t wait_ms);
void unlockI2cBus();

// 눈 LED 색을 지금 쓴다 (FR-10.4 · WBS 4.7.3). 초음파 모듈에 내장된 RGB 두 개를
// 같은 색으로 맞춘다. 버스를 5ms 만 기다리므로 제어 루프에서 불러도 된다.
// false 는 «못 썼다» 이며, 조용히 성공한 척하지 않는다 — 센서를 끈 빌드에서도
// false 다. 색은 바뀔 때만 쓰는 것이 부르는 쪽 책임이다.
bool writeEyeLed(uint8_t r, uint8_t g, uint8_t b);

// MP3 모듈(0x7B)에 한 명령을 쓴다 (FR-3.4 · WBS 4.7.20). 벤더 MP3Sensor 대신 이
// HAL 의 버스를 거친다(머리말). 눈 LED 와 같이 버스를 5ms 만 기다리고, 센서를 끈
// 빌드에서는 false 다. 명령 사이 간격은 부르는 쪽(mp3_player.h)이 지킨다.
bool writeMp3Volume(uint8_t volume);  // 0~30
bool writeMp3Track(uint16_t track);   // 1 이상은 그 트랙 재생, 0 은 정지

// One physical sensor set; instantiate once. begin() only starts the dedicated
// task: true means task creation succeeded, not that any sensor passed its test.
// All Wire/ADC operations, including initialization, occur inside that task.
class SensorHal {
 public:
  bool begin();
  // Nonblocking snapshot copy. Contention or stale data yields valid=false.
  SensorSnapshot snapshot(uint32_t now_ms) const;
  // Separate 1 Hz diagnostic copy; do not burden the normal sensor snapshot.
  // False means disabled/not published/contended, never zero-cost execution.
  static bool performance_snapshot(SensorPerformanceSnapshot& out);
  static bool enabled() { return MECHADOG_ENABLE_SENSORS != 0; }
};

}  // namespace mechadog

#endif  // MECHADOG_SENSOR_HAL_H
