#include "dev_bmi088_yaw.h"
#include "bmi088_runtime_stub.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static uint32_t now;
static Bmi088YawObject yaw;
static Bmi088Object sensor;
static void Step(uint32_t dt) {now+=dt;Bmi088YawUpdate(&yaw,&sensor,now);}
static void Init(uint32_t start) {
  now=start;Bmi088TestReset(&sensor);Bmi088YawInit(&yaw,now,2,1);
}
static void UntilReady(void) {
  for(int i=0;i<600 && !yaw.ready;i++) Step(2);
  assert(yaw.ready && sensor.is_gyro_offset_inited);
}
static void TestStartupAndMotion(void) {
  Init(0);
  Step(0);assert(g_imu_test.polls==0);
  for(int i=0;i<299;i++) {Step(2);assert(!yaw.ready);}
  assert(g_imu_test.heats==299 && g_imu_test.commits==0);
  UntilReady();
  assert(yaw.last_window.accepted && yaw.last_window.samples>=200);
  assert(yaw.last_window.duration_ms>=400 && yaw.accepted_windows==1);
  assert(fabsf(sensor.gyro_offset[2]-0.011f)<1e-6f);
  unsigned commits=g_imu_test.commits;
  g_imu_test.gyro[2]=111;float start=yaw.angle;
  for(int i=0;i<100;i++) Step(2);
  assert(fabsf(yaw.angle-start-0.02f)<1e-5f);
  assert(g_imu_test.commits==commits); // never learn true motion as bias

  Init(0);sensor.gyro_offset[0]=0.02f;
  g_imu_test.gyro[0]=200; // low-variance, obvious steady rotation
  for(int i=0;i<2500;i++) {Step(2);assert(!yaw.ready);}
  assert(yaw.rejected_windows>3 && g_imu_test.commits==0);
  assert(sensor.gyro_offset[0]==0.02f);
  assert(yaw.last_window.reject_reason & kBmi088YawRejectMean);
  assert(yaw.last_window.reject_axes & 1U);
  assert(yaw.last_window.mean[0]>0.19f && yaw.last_window.stddev[0]<1e-5f);
  g_imu_test.gyro[0]=10;UntilReady();
  assert(fabsf(sensor.gyro_offset[0]-0.01f)<1e-6f);

  Init(0);
  for(int i=0;i<500;i++) {g_imu_test.gyro[1]=(i&1)?30:-30;Step(2);assert(!yaw.ready);}
  assert(yaw.last_window.reject_reason & kBmi088YawRejectRange);
  assert(yaw.last_window.reject_axes & 2U);
  assert(yaw.last_window.range[1]>0.059f && yaw.last_window.stddev[1]>0.02f);
  g_imu_test.gyro[1]=-2;UntilReady();
}
static void TestReadAndTimingRecovery(void) {
  Init(0);UntilReady();yaw.angle=1.3f;
  float old_offset[3];memcpy(old_offset,sensor.gyro_offset,sizeof(old_offset));
  g_imu_test.read_ok=false;
  for(int i=0;i<10;i++) {Step(2);assert(!yaw.ready && yaw.rate==0);}
  assert(yaw.status==kBmi088NoSensor && yaw.read_errors==10);
  assert(sensor.heater_duty_ratio==0 && sensor.is_heater_enabled);
  assert(memcmp(old_offset,sensor.gyro_offset,sizeof(old_offset))==0);
  g_imu_test.read_ok=true;UntilReady();
  assert(yaw.accepted_windows==2 && fabsf(yaw.angle-1.3f)<1e-6f);
  assert(sensor.heater_duty_ratio>0);
  Step(100);assert(!yaw.ready && yaw.rate==0 && yaw.status==kBmi088SampleTimingError);
  assert(yaw.timing_errors==1);UntilReady();

  Init(0);
  for(int i=0;i<160;i++)Step(2);
  assert(yaw.samples>0);
  g_imu_test.read_ok=false;Step(2);
  assert(yaw.last_window.reject_reason==kBmi088YawRejectRead);
  assert(yaw.last_window.samples>0 && !yaw.ready);
  g_imu_test.read_ok=true;UntilReady();
}
static void TestInvalidDataAndWrap(void) {
  Init(UINT32_MAX-300U);UntilReady();assert(yaw.ready); // timer wrap during window
  g_imu_test.temperature=NAN;Step(2);
  assert(!yaw.ready && sensor.heater_duty_ratio==0);
  g_imu_test.temperature=25;UntilReady();
  g_imu_test.corrected_nan=true;Step(2);assert(!yaw.ready);
  g_imu_test.corrected_nan=false;UntilReady();
  sensor.gyro_sensitivity=INFINITY;Step(2);assert(!yaw.ready);
  sensor.gyro_sensitivity=0.001f;UntilReady();
  sensor.is_heater_enabled=false;
  Step(100);UntilReady();assert(!sensor.is_heater_enabled);
  Bmi088YawUpdate(NULL,&sensor,now); // invalid pointers fail closed
  Bmi088YawUpdate(&yaw,NULL,now+2);assert(!yaw.ready);
}
static void TestSparseSamplesAndOneBadSample(void) {
  Init(0);
  for(int i=0;i<400;i++) Step(1);
  assert(!yaw.ready); // sample count alone never bypasses required duration
  UntilReady();
  unsigned polls=g_imu_test.polls;
  for(int i=0;i<1000;i++)Step(0);
  assert(g_imu_test.polls==polls);
  Init(0);
  for(int i=0;i<200;i++)Step(2);
  g_imu_test.gyro[0]=200;Step(2);g_imu_test.gyro[0]=10;
  for(int i=0;i<110;i++)Step(2);
  assert(!yaw.ready && yaw.rejected_windows>=1);
  UntilReady(); // a rejected spike is not a permanent failure
}
static void TestInstallTransform(void) {
  Init(0);
  const float matrix[9]={0,1,0,0,0,1,1,0,0};
  memcpy(sensor.install_matrix,matrix,sizeof(matrix));
  Bmi088YawInit(&yaw,now,0,-1);UntilReady();
  // Bias must be committed in raw sensor axes, but yaw rate uses the
  // installation-corrected body axes and the configured sign.
  assert(fabsf(sensor.gyro_offset[1]+0.002f)<1e-6f);
  g_imu_test.gyro[1]=98;Step(2);
  assert(fabsf(yaw.rate+0.1f)<1e-6f);
  assert(fabsf(yaw.angle+0.0002f)<1e-6f);
  Bmi088YawInit(&yaw,now,3,1);Step(2);assert(!yaw.ready);
  Bmi088YawInit(&yaw,now,2,0);Step(2);assert(!yaw.ready);
}

int main(void) {
  TestStartupAndMotion();TestReadAndTimingRecovery();
  TestInvalidDataAndWrap();TestSparseSamplesAndOneBadSample();TestInstallTransform();
  puts("PASS: streaming still-window calibration, >3 motion rejections then recovery, diagnostics, no bias learning while ready, read/timing/NaN recovery, heater safety, timer wrap and duplicate ticks");
}
