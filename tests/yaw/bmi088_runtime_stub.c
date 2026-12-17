#include "bmi088_runtime_stub.h"
#include <math.h>
#include <stddef.h>
#include <string.h>
Bmi088TestSource g_imu_test;
void Bmi088TestReset(Bmi088Object *s) {
  *s=(Bmi088Object){.is_inited=true,.is_heater_enabled=true,.gyro_sensitivity=0.001f,
    .install_matrix={1,0,0,0,1,0,0,0,1}};
  g_imu_test=(Bmi088TestSource){.gyro={10,-2,11},.temperature=25,.read_ok=true};
}
Bmi088Status Bmi088Update(Bmi088Object *s) {
  g_imu_test.polls++;
  if(s==NULL || !s->is_inited || !g_imu_test.read_ok) return kBmi088NoSensor;
  float gyro[3];
  for(int i=0;i<3;i++) {
    s->raw.gyro[i]=g_imu_test.gyro[i];
    gyro[i]=s->gyro_sensitivity*s->raw.gyro[i]-s->gyro_offset[i];
  }
  for(int i=0;i<3;i++) {
    s->corrected_gyro[i]=0;
    for(int j=0;j<3;j++) s->corrected_gyro[i]+=s->install_matrix[i*3+j]*gyro[j];
  }
  if(g_imu_test.corrected_nan) s->corrected_gyro[2]=NAN;
  s->temperature=g_imu_test.temperature;
  return kBmi088NoError;
}
void Bmi088SetGyroOffset(Bmi088Object *s,const float offset[3]) {
  memcpy(s->gyro_offset,offset,sizeof(s->gyro_offset));s->is_gyro_offset_inited=true;
  g_imu_test.commits++;
}
float Bmi088HeaterControl(Bmi088Object *s) {
  g_imu_test.heats++;s->heater_duty_ratio=0.5f;return 0.5f;
}
void Bmi088HeaterPause(Bmi088Object *s) {
  g_imu_test.pauses++;if(s!=NULL)s->heater_duty_ratio=0;
}
