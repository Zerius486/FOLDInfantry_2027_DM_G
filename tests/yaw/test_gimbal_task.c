// Extracted production manual/Pitch functions; no IMU or Yaw handshake mocks.
#include "alg_yaw_velocity.h"
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#include <stdio.h>
#define M_PI 3.14159265358979323846
static float g_yaw_pending_mouse_delta,requested;
static struct {struct{int ch1,sw1;}rocker;}g_dt7_object;
static uint32_t tick=7000,remote_tick=7000,masked;
#define osKernelGetTickCount() tick
#define __get_PRIMASK() masked
#define __disable_irq() (masked=1)
#define __enable_irq() (masked=0)
#define Dt7FrameCount() 1U
#define Dt7LastUpdateTick() remote_tick
#define StandardGimbalYawRateCommand() requested
#define SwitchIsDown(x) ((x)==2)
#define SwitchIsMid(x) ((x)==3)
#define SwitchIsUp(x) ((x)==1)
#define StandardPitchEnable() ((void)0)
#define FdcanTransmit(...) ((void)0)
#define DmMotorPackMit(motor, data) ((void)(motor), (void)(data))
enum{kStandardDt7OfflineTimeoutMs=100,kStandardDmFeedbackTimeoutMs=500,
 kStandardDmEnableBootWindowMs=1000,kStandardDmEnableRetryPeriodMs=100,
 kStandardGimbalPeriodMs=2,kStandardChassisPeriodMs=2,kStandardChassisLinkDivider=5};
static const float kStandardGimbalYawMaxOmegaRadps=3;
typedef struct{struct{float angle,given_angle,given_omega,given_torque;uint8_t error_code;}state;}DmMotor;
typedef enum{kStandardPitchModeIdle,kStandardPitchModeFoldingAlign,kStandardPitchModeFolding,
 kStandardPitchModeFolded,kStandardPitchModeUnfolding,kStandardPitchModeUnfolded}StandardPitchMode;
static StandardPitchMode g_standard_pitch_mode;
static DmMotor g_standard_pitch_p1,g_standard_pitch_p2;
static uint32_t g_standard_pitch_p1_last_rx_tick,g_standard_pitch_p2_last_rx_tick,
 g_standard_pitch_start_tick,g_standard_pitch_last_enable_tick,g_standard_pitch_step_start_tick;
static bool g_standard_pitch_switch_armed,g_standard_pitch_hold_prev,
 g_standard_pitch_initialized,g_standard_pitch_transition_fault;
static float g_standard_pitch_p1_cmd,g_standard_pitch_p2_cmd,g_standard_pitch_transition_progress;
static const float g_standard_pitch_p1_folded=1.65f,g_standard_pitch_p1_unfolded=3.17f,
 g_standard_pitch_p2_collinear=-2.259f,g_standard_pitch_p2_forward=-0.734f,
 g_standard_pitch_p2_up_limit=-2.227f,g_standard_pitch_p2_down_limit=-0.289f,
 kStandardPitchModeRateRadps=0.3f,kStandardPitchStickDeadband=0.05f,
 kStandardPitchStickRateMaxRadps=1.5f,kStandardPitchModeToleranceRad=0.05f;
static const uint32_t kStandardPitchModeTimeoutMs=15000;
#include "gimbal_functions.h"
int main(void){
  // No sensor/telemetry object exists here: direct manual control cannot read it.
  g_standard_pitch_mode=kStandardPitchModeUnfolded;
  requested=2;assert(StandardManualYawRate()==2);
  requested=-2;assert(StandardManualYawRate()==-2);
  requested=0;assert(StandardManualYawRate()==0);
  requested=20;assert(StandardManualYawRate()==3);
  requested=0;g_yaw_pending_mouse_delta=0.005f;
  assert(fabsf(StandardManualYawRate()-0.5f)<1e-6f && g_yaw_pending_mouse_delta==0);
  masked=1;requested=1;assert(StandardManualYawRate()==1 && masked==1);masked=0;
  for(int mode=0;mode<5;mode++){
    g_standard_pitch_mode=(StandardPitchMode)mode;g_yaw_pending_mouse_delta=0.1f;
    assert(StandardManualYawRate()==0 && g_yaw_pending_mouse_delta==0);
  }
  for(int n=0;n<4;n++){
    g_standard_pitch_p1_last_rx_tick=g_standard_pitch_p2_last_rx_tick=tick;
    g_standard_pitch_p1.state.error_code=g_standard_pitch_p2.state.error_code=1;
    g_standard_pitch_mode=kStandardPitchModeUnfolded;
    g_standard_pitch_initialized=g_standard_pitch_switch_armed=true;g_dt7_object.rocker.sw1=3;
    if(n==0)g_standard_pitch_p1_last_rx_tick=tick-501;
    if(n==1)g_standard_pitch_p2_last_rx_tick=tick-501;
    if(n==2)g_standard_pitch_p1.state.error_code=0;
    if(n==3)g_standard_pitch_p2.state.error_code=10;
    StandardGimbalPitchUpdate();
    assert(!StandardPitchYawAllowed() && !g_standard_pitch_initialized && !g_standard_pitch_switch_armed);
    g_standard_pitch_p1_last_rx_tick=g_standard_pitch_p2_last_rx_tick=tick;
    g_standard_pitch_p1.state.error_code=g_standard_pitch_p2.state.error_code=1;
    g_standard_pitch_p1.state.angle=1.1f;g_standard_pitch_p2.state.angle=-1.2f;
    StandardGimbalPitchUpdate();
    assert(!StandardPitchYawAllowed() && g_standard_pitch_p1_cmd==1.1f && g_standard_pitch_p2_cmd==-1.2f);
  }
  puts("PASS: direct stick velocity without IMU/handshake, unfolded-only, mouse input, Pitch feedback recovery");
}
