#ifndef BMI088_RUNTIME_STUB_H
#define BMI088_RUNTIME_STUB_H
// Test-only stand-in for HAL-heavy BMI088 data layout. The runtime .c itself
// is compiled unmodified. Defining the real header guard skips HAL includes.
#define DEV_BMI088_H
#include <stdbool.h>
#include <stdint.h>
typedef enum {
  kBmi088NoError=0, kBmi088CalibrateMotionError=0x23,
  kBmi088CalibrationPending=0x24, kBmi088SampleTimingError=0x25,
  kBmi088NoSensor=255
} Bmi088Status;
typedef struct {
  bool is_inited,is_gyro_offset_inited,is_heater_enabled;
  float gyro_sensitivity,gyro_offset[3],corrected_gyro[3],temperature;
  float install_matrix[9],heater_duty_ratio;
  struct {int16_t gyro[3];}raw;
} Bmi088Object;
Bmi088Status Bmi088Update(Bmi088Object *sensor);
void Bmi088SetGyroOffset(Bmi088Object *sensor,const float offset[3]);
float Bmi088HeaterControl(Bmi088Object *sensor);
void Bmi088HeaterPause(Bmi088Object *sensor);
typedef struct {
  int16_t gyro[3];
  float temperature;
  bool read_ok,corrected_nan;
  unsigned polls,heats,pauses,commits;
} Bmi088TestSource;
extern Bmi088TestSource g_imu_test;
void Bmi088TestReset(Bmi088Object *sensor);
#endif
