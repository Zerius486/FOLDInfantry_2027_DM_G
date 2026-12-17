#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <math.h>
typedef enum {kBmi088NoError=0,kBmi088NoSensor=255,kBmi088CalibrateMotionError=0x23}Bmi088Status;
typedef struct {bool is_inited,is_gyro_offset_inited;float gyro_offset[3],gyro_sensitivity;
  struct {int16_t gyro[3];}raw;
  void *heater_htim;uint32_t heater_channel;float heater_duty_ratio;bool is_heater_enabled;
}Bmi088Object;
static int scenario,sample;
static bool Bmi088ReadRawGyro(Bmi088Object *m){
  ++sample;if(scenario==3 && sample==3)return false;
  for(int i=0;i<3;i++)m->raw.gyro[i]=(scenario==1?(sample%2?100:-100):(scenario==2?200:2));
  return true;
}
static unsigned pwm_calls;
static void PwmSetDutyRatio(void *timer,uint32_t channel,float duty) {
  (void)timer;(void)channel;assert(duty==0);pwm_calls++;
}
#define HAL_Delay(ms) ((void)(ms))
#include "calibration_function.h"
int main(void){
  for(scenario=0;scenario<5;scenario++){
    sample=0;Bmi088Object m={.is_inited=true,.is_gyro_offset_inited=true,
      .gyro_offset={0.01f,0.02f,0.03f},.gyro_sensitivity=0.001f};
    if(scenario==4)m.gyro_sensitivity=NAN;
    Bmi088Status s=Bmi088CalibrateGyroOffset(&m,20,1);
    if(scenario==0){assert(s==kBmi088NoError);assert(fabsf(m.gyro_offset[0]-0.002f)<1e-6f);}
    else{assert(s!=kBmi088NoError && m.gyro_offset[0]==0.01f && m.gyro_offset[2]==0.03f);}
  }
  assert(Bmi088CalibrateGyroOffset(NULL,20,1)==kBmi088NoSensor);
  Bmi088Object heater={.heater_htim=&sample,.is_heater_enabled=true,.heater_duty_ratio=1};
  Bmi088HeaterPause(&heater);
  assert(heater.is_heater_enabled && heater.heater_duty_ratio==0 && pwm_calls==1);
  Bmi088HeaterDisable(&heater);
  assert(!heater.is_heater_enabled && heater.heater_duty_ratio==0 && pwm_calls==2);
  Bmi088HeaterPause(NULL);Bmi088HeaterDisable(NULL);

  puts("PASS: actual BMI088 calibration accepts still samples, rejects motion/steady rotation/read failure/NaN without erasing valid offsets");
}
