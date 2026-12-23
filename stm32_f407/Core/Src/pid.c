#include "config.h"
#include "pid.h"
#include <math.h>

typedef struct {
 float rpm, integral, target, boost, slow_ms;
 int profile;
} SpeedLoop;
static SpeedLoop loops[3];

static float limit(float x,float lo,float hi){
 return fminf(hi,fmaxf(lo,x));
}

// 旋转轻载单独插值，平移使用每轮分方向的实测参考点。
static float feed(unsigned k,int profile,float goal,float *start){
 static const float rot[6][3]=ROT_RPM, duty[3]=ROT_PWM;
 static const float move[6]=MOVE_REF_RPM, side[6]=SIDE_REF_RPM;
 if(!profile){
  *start=duty[0];
  const float *r=rot[k];
  if(goal<r[0]) return duty[0]*goal/r[0];
  unsigned j=goal<r[1]?0:1;
  return duty[j]+(duty[j+1]-duty[j])*limit((goal-r[j])/(r[j+1]-r[j]),0,1);
 }
 float ref=profile==2 ? side[k] : move[k];
 *start=(profile==2 && k>=2) ? SIDE_REF_DUTY : MOVE_REF_DUTY;
 if(goal<ref) return *start*goal/ref;
 return *start+(goal-ref)*MOVE_EXTRA_PER_RPM;
}

float PID_Step(unsigned i,float target,float rpm,int moving,int profile,float dt){
 static const float gains[3][3]=PID_GAINS;
 if(i>=3) return 0;
 SpeedLoop *s=&loops[i];
 if(!moving || fabsf(target)<0.5f || !isfinite(target) || !isfinite(rpm)){
  *s=(SpeedLoop){0};
  return 0;
 }
 if(!(dt>0.f && dt<=0.05f)) dt=CONTROL_MS*0.001f;
 float sign=target>0?1.f:-1.f, goal=fabsf(target);
 if(s->profile!=profile || target*s->target<=0){
  *s=(SpeedLoop){0};
  s->rpm=rpm;
 }
 float last=s->rpm;
 s->rpm+=RPM_ALPHA*(rpm-last);
 s->profile=profile;
 s->target=target;
 float measured=sign*s->rpm, raw=sign*rpm;
 float start, ff=feed(2*i+(target<0),profile,goal,&start);
 float cap=profile ? MOVE_CAP : ROT_CAP;
 float err=goal-measured, ms=dt*1000.f;
 // 起步或中途失速时抬高输出下限。微调与明显反向反馈不额外加力。
 if(goal<START_MIN_RPM || measured>=goal || raw>=goal || raw < -8.f || measured < -8.f){
  s->slow_ms=s->boost=0;
 }else if(measured<0.3f*goal || (s->boost>0 && measured<0.7f*goal)){
  s->slow_ms=fminf(BOOST_DELAY_MS,s->slow_ms+ms);
  if(s->slow_ms>=BOOST_DELAY_MS){
   float top=fminf(cap,start+0.05f);
   s->boost=fminf(top,fmaxf(start,s->boost)+(top-start)*ms/BOOST_RAMP_MS*limit(err/goal,0,1));
  }
 }else{
  s->slow_ms=0;
  s->boost=fmaxf(0,s->boost-cap*ms/BOOST_RELEASE_MS);
 }
 // 输出按目标方向计算，超速时卸力，避免 PID 反打方向脚。
 float base=ff+gains[i][0]*err-gains[i][2]*sign*(s->rpm-last)/dt;
 float u=base+s->integral;
 if(!((err>0 && (u>=cap || u<s->boost)) || (err<0 && u<=0)))
  s->integral=limit(s->integral+gains[i][1]*err*dt,-PID_I_LIMIT,PID_I_LIMIT);
 return sign*limit(base+s->integral,s->boost,cap);
}
