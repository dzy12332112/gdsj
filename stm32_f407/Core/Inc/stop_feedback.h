#pragma once
#include "config.h"
#include <stdint.h>
#include <math.h>

// Observed 50..150 ms same-direction restarts during keyboard operation.
// Leave the existing electrical brake alone throughout this interval.
#define STOP_OBSERVE_MS 160U
#define STOP_END_MS 300U

// Diagnostic only. Signed damping demand, dimensionless, NOT a speed or PWM.
// No connection to the motor outputs. The experimental scale is 100 at 200 RPM.
typedef struct {
 uint32_t since,previous;
 int running,armed,sign[3];
 float x,y;
} StopFeedback;

static inline void StopFeedback_Step(StopFeedback *s,uint32_t now,int valid,
                                    float x,float y,float w,const float rpm[3],
                                    float gyro,int demand[3]){
 demand[0]=demand[1]=demand[2]=0;
 float speed2=x*x+y*y;
 if(!valid || w!=0.f || !(speed2<=.51f*.51f) || !(fabsf(gyro)<2.f) ||
    !(fabsf(rpm[0])<350.f && fabsf(rpm[1])<350.f && fabsf(rpm[2])<350.f)){
  *s=(StopFeedback){0};
  return;
 }
 if(now-s->previous>15U) *s=(StopFeedback){0};
 s->previous=now;
 if(x || y){
  // Require 200 ms of uninterrupted translation in one direction.
  if(!s->running || s->x*x+s->y*y<.98f*sqrtf((s->x*s->x+s->y*s->y)*speed2)){
   s->since=now;
   s->x=x;s->y=y;
  }
  s->running=1;
  s->armed=now-s->since>=200U;
  for(int i=0;i<3;i++) s->sign[i]=(rpm[i]>12.f)-(rpm[i]<-12.f);
  return;
 }
 if(s->running){s->running=0;s->since=now;}
 if(!s->armed) return;
 uint32_t elapsed=now-s->since;
 float mean=(rpm[0]+rpm[1]+rpm[2])/3.f;
 // Replace the encoder yaw component with the gyro in board coordinates.
 float yaw_rpm=gyro*BASE_R*60.f/(6.283185307f*WHEEL_R);
 if(elapsed>=STOP_END_MS || fabsf(mean-yaw_rpm)>35.f){
  s->armed=0;
  return;
 }
 for(int i=0;i<3;i++){
  int sign=s->sign[i];
  float roll=rpm[i]-mean+yaw_rpm;
  // Never request wheel reversal after near-zero or inconsistent feedback.
  if(sign*rpm[i]<=8.f || sign*roll<=8.f){s->sign[i]=0;continue;}
  if(elapsed<STOP_OBSERVE_MS) continue;
  float strength=.5f*(fminf(fabsf(rpm[i]),fabsf(roll))-8.f);
  demand[i]=-sign*(int)fminf(100.f,strength);
 }
}
