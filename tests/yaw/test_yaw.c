#include "alg_yaw_velocity.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static const YawVelocityConfig config = {4.0f, 3.0f, 8.0f, 20.0f, 0.35f, 0.02f};
static void Near(float x, float y, float tolerance) {
  if (!(fabsf(x-y) < tolerance)) {
    fprintf(stderr, "expected %.8f, got %.8f (tol %.8f)\n", y,x,tolerance);
    assert(0);
  }
}
static void TestBoundaries(void) {
  YawVelocityState s = {0};
  Near(YawRescaledDeadband(0.05f,0.05f),0,1e-6f);
  assert(YawRescaledDeadband(0.05001f,0.05f) < 0.0001f);
  Near(YawRescaledDeadband(1,0.05f),1,1e-6f);
  Near(YawRescaledDeadband(-1,0.05f),-1,1e-6f);
  Near(YawRescaledDeadband(NAN,0.05f),0,1e-6f);
  Near(YawWrapPi(3.15f),3.15f-6.283185307f,1e-6f);
  // Disabled and resumed: never chase the previous angle.
  YawVelocityReset(&s,1);
  for(int i=0;i<100;i++) YawVelocityStep(&s,&config,1,3,0,0.002f,true);
  Near(YawVelocityStep(&s,&config,2,3,0.5f,0.002f,false),0,1e-6f);
  Near(s.target_angle,2,1e-6f);
  Near(YawVelocityStep(&s,&config,2,3,0.5f,0.002f,true),0,1e-6f);
  // Blocked for 30 s: no unbounded accumulated travel on release.
  for(int i=0;i<15000;i++) YawVelocityStep(&s,&config,2,3,0,0.002f,true);
  assert(fabsf(YawWrapPi(s.target_angle-2)) <= 0.35001f);
  Near(YawVelocityStep(&s,&config,2,0,0,0.2f,true),0,1e-6f);
  Near(YawVelocityStep(&s,&config,NAN,0,0,0.002f,true),0,1e-6f);
  Near(YawVelocityStep(&s,&config,0,INFINITY,0,0.002f,true),0,1e-6f);
  Near(YawVelocityStep(&s,&config,0,0,NAN,0.002f,true),0,1e-6f);
  Near(YawVelocityStep(&s,&config,0,0,0,0,true),0,1e-6f);
  Near(YawVelocityStep(&s,&config,0,0,0,-1,true),0,1e-6f);
  YawVelocityReset(&s,0); YawVelocityStep(&s,&config,0,0,0,0.002f,true);
  // External displacement must NOT permanently move the target heading.
  YawVelocityStep(&s,&config,0.7f,0,0,0.002f,true);
  Near(s.target_angle,0,1e-6f);
  Near(YawJointVelocity(0,0,4,-1,5,40,0.002f,true),0.08f,1e-6f);
  Near(YawJointVelocity(4,0,4,-1,5,40,0.002f,true),4,1e-6f);
  Near(YawJointVelocity(4,0,4,-1,5,40,0.002f,false),0,1e-6f);
  Near(YawJointVelocity(4,0,NAN,-1,5,40,0.002f,true),0,1e-6f);
  Near(YawJointVelocity(4,0,4,0,5,40,0.002f,true),0,1e-6f);
  Near(YawJointVelocity(4,0,4,-1,5,40,0.1f,true),0,1e-6f);
}

// Delayed zero-order-hold CAN + 2 ms chassis task + first-order velocity servo.
// No claim that this is an identified model of the assembled robot.
static void Simulate(float tau, float gain, int delay, float base, float sign,
                     bool impulse, bool quantize) {
  const float h=0.002f;
  float history[64]={0};
  YawVelocityState s={0};
  float angle=0, joint=0, motor=0, maximum=0, tail=0;
  for(int i=0;i<7500;i++) {
    float t=i*h;
    float input=(!impulse && t>0.5f && t<3.0f)?2.5f:0;
    float moving_base=(t>0.5f && t<8.0f)?base:0;
    if(impulse && i==500) {angle+=0.6f; joint+=1.0f;}
    float world=YawVelocityStep(&s,&config,YawWrapPi(angle),input,0,h,true);
    if(i%5==0) history[(i/5)%64]=world;
    int sample=i/5-delay;
    float received=sample>=0?history[sample%64]:0;
    if(quantize) received=truncf(received*1000.0f)/1000.0f;
    motor=YawJointVelocity(motor,received,moving_base,sign,5,40,h,true);
    float demanded=sign*motor*gain;
    joint+=(demanded-joint)*(1.0f-expf(-h/tau));
    angle+=(joint+moving_base)*h;
    assert(isfinite(angle) && fabsf(motor)<=5.00001f);
    if(fabsf(angle)>maximum) maximum=fabsf(angle);
    if(i>6500) tail=fmaxf(tail,fabsf(YawWrapPi(s.target_angle-angle)));
  }
  if(!(tail<0.012f && maximum<12.0f)) {
    fprintf(stderr,"unstable: tau=%.3f gain=%.2f delay=%d base=%.1f sign=%.1f impulse=%d tail=%.5f peak=%.3f\n",
      tau,gain,delay,base,sign,impulse,tail,maximum);
    assert(0);
  }
}
static void ShowOldLoopCounterexample(void) {
  // A one-sample transport delay and otherwise ideal speed servo are enough:
  // u[k] = -6*angle[k] - omega[k], omega[k+1]=u[k].
  float a=0.001f,v=0;
  for(int i=0;i<300;i++) {float u=-6*a-v;v=u;a+=0.01f*v;}
  assert(fabsf(a)>0.01f);
  printf("Old unity-rate feedback counterexample: initial angle 0.001 rad, after 3 s %.5f rad\n",a);
}
int main(void) {
  TestBoundaries();
  ShowOldLoopCounterexample();
  const float taus[]={0.005f,0.02f,0.05f,0.10f,0.15f};
  const float gains[]={0.7f,1.0f,1.3f};
  const float bases[]={-4,0,4};
  int count=0;
  for(int a=0;a<5;a++) for(int b=0;b<3;b++) for(int d=0;d<5;d++)
    for(int e=0;e<3;e++) for(int sign=0;sign<2;sign++) for(int kick=0;kick<2;kick++) {
      Simulate(taus[a],gains[b],d,bases[e],sign?-1:1,kick,true);count++;
    }
  printf("PASS: boundaries and %d delayed-servo cases (lag 5..150 ms, delay 0..40 ms, +/-4 rad/s base, both motor signs)\n", count);
  return 0;
}
