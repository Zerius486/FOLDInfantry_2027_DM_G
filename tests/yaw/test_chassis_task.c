// Extracted production task + actual DM packer. Only clock/link/peripherals mocked.
#include "alg_yaw_velocity.h"
#include "alg_gimbal_translation.h"
#include "dev_dm_motor.h"
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
typedef struct {struct {float given_omega,given_current;struct {float error_sum;}speed_loop;}state;} TestWheel;
static struct {DmMotor yaw;TestWheel wheel[4];uint32_t yaw_last_rx_tick,yaw_reenable_tick;
  bool yaw_fault_latched,imu_ready;float yaw_rate,yaw_angle,control_dt;}g_chassis_app;
typedef struct {bool enable,auto_spin,field_relative;float vx,vy,wz;} ChassisCommand;
typedef struct {float yaw_rate;} ChassisYawCommand; // no permission field
static uint32_t tick;
static bool c_online,y_online,c_enable;
static float requested_rate=0.5f,tx;
static int enable_frames,imu_init_calls,hfdcan1,hfdcan3;
static bool last_was_zero;
enum {kChassisMotorCount=4,kChassisCanDataLength=8,kChassisWheelCommandId=512,
  kChassisDmFeedbackTimeoutMs=100,kChassisDmEnableRetryPeriodMs=100,
  kChassisYawSetVelocityMode=0,kChassisControlPeriodMs=2};
static const float kChassisYawDirectionSign=-1,kChassisYawMaxRadps=5,kChassisYawMaxAccelRadps2=40;
#define osKernelGetTickCount() tick
#define ChassisImuUpdate() ((void)0)
static void FdcanTransmit(int *bus,uint8_t *b,uint32_t len,uint32_t id){
  if(bus!=&hfdcan1)return;
  assert(len==8 && id==0x203U);
  static const uint8_t enable[8]={255,255,255,255,255,255,255,252};
  if(memcmp(b,enable,8)==0){assert(last_was_zero);++enable_frames;last_was_zero=false;}
  else {assert(b[4]==0 && b[5]==0 && b[6]==0 && b[7]==0);
    memcpy(&tx,b,4);last_was_zero=tx==0;}
}
static const float kChassisMaxVxMps=5,kChassisMaxVyMps=5,kChassisMaxOmegaRadps=10,
  kChassisAutoSpinOmegaRadps=4,kChassisRadiusM=0.15f,kChassisWheelRadiusM=0.01f,
  kChassisNoRefereeCurrentScale=0.5f;
static float wheel_targets[4];
#define ChassisClearIntegralAtStop(target) ((void)(target))
#define ChassisRampWheelOmega(target) memcpy(wheel_targets,target,sizeof(wheel_targets))
#define DjiMotorCurrentCalculate(motor) ((void)(motor))
#define ChassisPackWheelCurrents(data) ((void)(data))
static bool ChassisLinkGetCommand(ChassisCommand *c){*c=(ChassisCommand){.enable=c_enable};return c_online;}
static bool ChassisLinkGetYawCommand(ChassisYawCommand *y){y->yaw_rate=requested_rate;return y_online;}
static void ChassisInitMotors(void){DmMotorInit(&g_chassis_app.yaw,kDmMotorTypeJ4310,kDmMotorModeVelocity,3,0x13);}
#define FdcanInit(bus,callback) ((void)(bus))
#define ChassisLinkInit() ((void)0)
#define ChassisYawSetVelocityMode() ((void)0)
#define osDelay(ms) ((void)(ms))
static void ChassisInitImu(void){assert(enable_frames==1);++imu_init_calls;}
static void ChassisYawTransmit(void);
#include "chassis_functions.h"

static void TestGImuThroughRealWheelControl(void) {
  const float pi=3.14159265358979323846f;
  const float headings[]={-pi,-pi/2,0,pi/2,pi};
  const float vectors[][2]={{1,0},{-1,0},{0,1},{0,-1},{1,1},{1,-1},{-1,1},{0.2f,-0.3f}};
  unsigned cases=0;
  for(unsigned g=0;g<5;g++)for(unsigned c=0;c<5;c++)for(unsigned v=0;v<8;v++){
    float x=vectors[v][0],y=vectors[v][1],length=hypotf(x,y);
    if(length>1){x/=length;y/=length;}
    GimbalTranslation translation=GimbalTranslationFromImu(vectors[v][0],vectors[v][1],headings[g],true);
    ChassisCommand command={.vx=translation.vx,.vy=translation.vy,.field_relative=translation.field_relative};
    g_chassis_app.imu_ready=true;g_chassis_app.yaw_angle=headings[c];
    ChassisControl(&command); // actual C projection and actual four-wheel inverse kinematics
    float actual_x=(-wheel_targets[0]-wheel_targets[1]+wheel_targets[2]+wheel_targets[3])*
        kChassisWheelRadiusM/(4*0.707f);
    float actual_y=(wheel_targets[0]-wheel_targets[1]-wheel_targets[2]+wheel_targets[3])*
        kChassisWheelRadiusM/(4*0.707f);
    float relative=headings[g]-headings[c];
    assert(fabsf(actual_x-kChassisMaxVxMps*(cosf(relative)*x-sinf(relative)*y))<0.0001f);
    assert(fabsf(actual_y-kChassisMaxVyMps*(sinf(relative)*x+cosf(relative)*y))<0.0001f);
    cases++;
  }
  // Invalid/unready G heading preserves the already fixed body-relative path.
  for(int ready=0;ready<2;ready++){
    GimbalTranslation translation=GimbalTranslationFromImu(0.5f,0,pi/2,false);
    ChassisCommand command={.vx=translation.vx,.vy=translation.vy,.field_relative=translation.field_relative};
    g_chassis_app.imu_ready=ready;g_chassis_app.yaw_angle=pi/2;ChassisControl(&command);
    assert(fabsf(wheel_targets[0]+176.75f)<0.001f && wheel_targets[1]<0 && wheel_targets[2]>0);
  }
  printf("PASS: %u G-IMU-to-real-C-wheel direction cases, including simultaneous heading changes\n",cases);
}

int main(void){
  assert(ChassisTaskInit()==2 && enable_frames==1 && imu_init_calls==1 && tx==0);
  ChassisTaskLoop();assert(enable_frames==1 && tx==0);
  tick=99;ChassisTaskLoop();assert(enable_frames==1);
  tick=100;ChassisTaskLoop();assert(enable_frames==2 && tx==0);

  tick=2000;enable_frames=0;
  g_chassis_app.yaw_last_rx_tick=tick;g_chassis_app.yaw.state.error_code=1;
  // The IMU flag does not affect any command combination. No Yaw permit exists.
  for(int n=0;n<16;n++){
    c_online=n&1;c_enable=n&2;y_online=n&4;g_chassis_app.imu_ready=n&8;
    g_chassis_app.yaw_rate=4;g_chassis_app.control_dt=NAN;
    g_chassis_app.yaw.state.given_omega=0;ChassisTaskLoop();
    assert(fabsf(tx-((n&7)==7?-0.08f:0))<1e-6f);
  }
  assert(enable_frames==0);
  c_online=c_enable=y_online=true;g_chassis_app.imu_ready=false;
  requested_rate=1;for(int i=0;i<100;i++){ChassisTaskLoop();}assert(fabsf(tx+1)<1e-6f);
  requested_rate=0;ChassisTaskLoop();assert(tx==0); // no base compensation on zero
  requested_rate=-1;for(int i=0;i<100;i++){ChassisTaskLoop();}assert(fabsf(tx-1)<1e-6f);
  requested_rate=0;ChassisTaskLoop();assert(tx==0);
  requested_rate=1;g_chassis_app.yaw_fault_latched=true;ChassisTaskLoop();assert(tx==0);
  g_chassis_app.yaw_fault_latched=false;g_chassis_app.yaw.state.error_code=10;ChassisTaskLoop();assert(tx==0);
  g_chassis_app.yaw.state.error_code=1;tick+=101;ChassisTaskLoop();assert(tx==0);
  g_chassis_app.yaw_last_rx_tick=tick;ChassisTaskLoop();assert(fabsf(tx+0.08f)<1e-6f);
  y_online=false;ChassisTaskLoop();assert(tx==0);
  y_online=true;c_enable=false;ChassisTaskLoop();assert(tx==0);

  tick+=101;g_chassis_app.yaw.state.error_code=0;
  int before=enable_frames;ChassisTaskLoop();assert(enable_frames==before+1 && tx==0);
  ChassisTaskLoop();assert(enable_frames==before+1);
  ChassisCommand drive={.vx=0.2f};
  g_chassis_app.imu_ready=true;g_chassis_app.yaw_angle=1.5707963268f;
  ChassisControl(&drive);assert(fabsf(wheel_targets[0]+70.7f)<0.001f && wheel_targets[1]<0);
  drive.field_relative=true;ChassisControl(&drive);assert(wheel_targets[0]<0 && wheel_targets[1]>0);
  g_chassis_app.imu_ready=false;ChassisControl(&drive);assert(wheel_targets[0]==0 && wheel_targets[1]==0);
  TestGImuThroughRealWheelControl();
  puts("PASS: power-on enable, direct joint speed without IMU/Yaw permit, immediate zero, faults/timeouts, wheel frames");
}
