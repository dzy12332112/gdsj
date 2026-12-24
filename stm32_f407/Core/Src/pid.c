#include "config.h"
#include "pid.h"
#include "m1_fit.h"
#include <math.h>

typedef struct {
 float rpm, integral, target, boost, slow_ms, tracking_ms, motion_ms;
 int profile;
} SpeedLoop;
static SpeedLoop loops[3];

static float limit(float x,float lo,float hi){
 return fminf(hi,fmaxf(lo,x));
}

// M1 only. Both raw and filtered feedback must confirm motion and lag.
// Preserve loaded feedforward. This term never accumulates or starts a stopped wheel.
static float m1_tracking(SpeedLoop *s,float goal,float raw,float measured,float ms){
 static const float gain[2]=M1_TRACK_GAIN, ceiling[2]=M1_TRACK_CAP;
 unsigned reverse=s->target<0.f;
 float lag=goal-fmaxf(raw,measured);
 // Both directions showed worse tracking at 350 RPM in the bench A/B.
 // Taper to zero one test spacing away from 250. Avoid startup boost in reverse.
 float band=limit(1.f-fabsf(goal-250.f)/100.f,0.f,1.f);
 if(raw<4.f || measured<4.f || band<=0.f){
  s->motion_ms=0.f;
  s->tracking_ms=0.f;
  return 0.f;
 }
 s->motion_ms=fminf(300.f,s->motion_ms+ms);
 if((reverse && s->motion_ms<300.f) || lag<=0.f){
  s->tracking_ms=0.f;
  return 0.f;
 }
 s->tracking_ms=fminf(60.f,s->tracking_ms+ms);
 float weight=limit((s->tracking_ms-20.f)/40.f,0.f,1.f);
 return band*weight*fminf(ceiling[reverse],gain[reverse]*lag);
}

// 旋转轻载单独插值，平移使用每轮分方向的实测参考点。
static float feed(unsigned k,int profile,float goal,float *start){
 static const float rot[6][3]=ROT_RPM, duty[3]=ROT_PWM;
 static const float move[6]=MOVE_REF_RPM, side[6]=SIDE_REF_RPM;
 if(profile==M1_BENCH_BASE || profile==M1_BENCH_TRACK){
  // Unloaded A/B only. Common baseline from 8% and 15% repeat measurements.
  *start=.08f;
  return .08f+(goal-230.f)*(.07f/280.f);
 }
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
 static const float short_gains[3][2]=SHORT_MOVE_GAINS;
 float mix=profile<3 ? limit((150.f-goal)/50.f,0.f,1.f) : 0.f;
 float kp=gains[i][0]+mix*(short_gains[i][0]-gains[i][0]);
 float ki=gains[i][1]+mix*(short_gains[i][1]-gains[i][1]);
 // Drop stored drive on a substantial step down, including the boost floor.
 if(mix>0.f && goal<=0.75f*fabsf(s->target)){
  s->integral=fminf(0.f,s->integral);
  s->boost=s->slow_ms=s->tracking_ms=0.f;
 }
 // 减速时按比例释放上一高目标积累的正积分，避免继续满占空比。
 if(s->integral>0.f && goal<fabsf(s->target))
  s->integral*=goal/fabsf(s->target);
 s->profile=profile;
 s->target=target;
 float measured=sign*s->rpm, raw=sign*rpm;
 unsigned k=2*i+(target<0);
 float start, ff=fminf(PWM_FULL,feed(k,profile,goal,&start));
 // 仅在短测转速附近平滑修正，区间外保留原标定曲线。
 static const float trim[3][6]=FF_TRIM;
 if(profile==0 || profile==1){
  float ref=profile==0 ? 33.3f : 56.1f;
  float weight=limit(1.f-fabsf(goal-ref)/(0.5f*ref),0.f,1.f);
  float scale=trim[profile][k];
  ff*=1.f-weight*(1.f-scale);
  // 低斜率区段限制到修正后的参考值，避免引入负斜率。
  if(goal<ref && scale<1.f){
   float unused;
   ff=fminf(ff,scale*feed(k,profile,ref,&unused));
  }
 }
 float cap=(profile==M1_BENCH_BASE || profile==M1_BENCH_TRACK) ? .15f : PWM_FULL;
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
 // 先消除加速期间积累的正积分，再按超调幅度降低输出上限。
 // 只比较目标和测量值，不根据固定 RPM 断开驱动。
 float margin=fmaxf(8.f,0.12f*goal);
 float excess=fminf(raw,measured)-goal-margin;
 if(excess>0.f){
  s->integral=fminf(0.f,s->integral);
  float span=fmaxf(25.f,0.45f*goal);
  cap=fminf(cap,ff*limit(1.f-excess/span,0.f,1.f));
 }
 float base=ff+kp*err-gains[i][2]*sign*(s->rpm-last)/dt;
 if(i==0 && profile!=M1_BENCH_BASE) base+=m1_tracking(s,goal,raw,measured,ms);
 // 积分可补足前馈和满幅之间的差额。饱和时只允许朝退出饱和的方向积分。
 float u=base+s->integral;
 float delta=ki*err*dt;
 if(err>0.f && u<cap)
  s->integral=fminf(PWM_FULL,s->integral+fminf(delta,cap-u));
 else if(err<0.f && u>0.f)
  s->integral=fmaxf(-PWM_FULL,s->integral+fmaxf(delta,-u));
 return sign*limit(base+s->integral,s->boost,cap);
}
