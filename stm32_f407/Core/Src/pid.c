#include "config.h"
#include "pid.h"
#include "m1_fit.h"
#include <math.h>
typedef struct {
 unsigned profile,index;
 float rpm,launch,rolling;
} GroundPoint;
#include "ground_fit.h"

typedef struct {
 float rpm, integral, target, boost, slow_ms, tracking_ms, motion_ms, age_ms;
 int profile, quick, loaded_start, rolling_start, probe_cut;
} SpeedLoop;
static SpeedLoop loops[3];
typedef struct {
 float prev,older,area[5],time[5],sum,elapsed;
 float run_fraction, moving_ms, recent_ms, load_ff, missing_ms, assist;
 unsigned pos,launched;
} M2History;
static M2History m2;

static float limit(float x,float lo,float hi){
 return fminf(hi,fmaxf(lo,x));
}

// Interpolate two monotone curves. Restrict the correction to the fitted
// range and keep the existing feedback cutbacks outside it.
static float ground_feed(unsigned k,int profile,float goal,float measured,
                         float mean,float kp,float fallback,float lead){
 if(profile!=1 && profile!=2) return fallback;
 for(unsigned j=1;j<sizeof ground_points/sizeof ground_points[0];j++){
  const GroundPoint *a=&ground_points[j-1], *b=&ground_points[j];
  if(a->index!=k || b->index!=k || a->profile!=(unsigned)profile ||
     b->profile!=(unsigned)profile || goal<a->rpm || goal>b->rpm) continue;
  float t=(goal-a->rpm)/(b->rpm-a->rpm);
  float progress=limit((fminf(measured,mean)/goal-.40f)/.45f,0.f,1.f);
  // Launch measurements include proportional drive. Subtract it once.
  // Do not raise launch duty after the start window or on reverse motion.
  float launch=a->launch+t*(b->launch-a->launch)-kp*goal;
  float rolling=a->rolling+t*(b->rolling-a->rolling);
  if(measured<0.f || mean<0.f) lead=0.f;
  return progress*rolling+(1.f-progress)*(lead*launch+(1.f-lead)*fallback);
 }
 return fallback;
}

// Extra duty is separate from the PI state. It cannot increase the stored
// integral or raise the existing launch floor when feedback disappears.
static float m2_start_assist(float goal,float raw,float measured,float mean,
                             float age,float ms,float duty){
 float fastest=fmaxf(fmaxf(raw,-m2.older),fmaxf(measured,mean));
 if(goal<12.f || goal>22.f || age>=M2_REV_ASSIST_END_MS || m2.launched ||
    m2.elapsed<.029f || ms>15.f || raw<1.5f || -m2.older<1.5f ||
    measured<2.f || mean<4.f || fastest>=.5f*goal || duty<M2_START_FF){
  m2.assist=0.f;
  return duty;
 }
 float headroom=M2_REV_ASSIST_CAP-M2_START_CAP;
 float lag=limit((.5f*goal-fastest)/(.15f*goal),0.f,1.f);
 float fade=limit((M2_REV_ASSIST_END_MS-age)/M2_REV_ASSIST_RISE_MS,0.f,1.f);
 float step=headroom*ms/M2_REV_ASSIST_RISE_MS;
 m2.assist=fminf(headroom*lag*fade,m2.assist+step);
 return fminf(M2_REV_ASSIST_CAP,duty+m2.assist);
}

// Signed values are positive in the requested direction. The rolling window
// contains actual elapsed times; a single pulse must not arm compensation.
static float loaded_m2(float goal,float raw,float measured,float mean,float ms){
 float end=M2_LOAD_HOLD_MS+M2_LOAD_FADE_MS;
 // A single 10 ms reading can cross the target while the wheel is still
 // below it over 50 ms. Preserve only the load already learned in motion.
 float excess=fminf(measured,mean)-goal;
 float margin=fmaxf(3.f,.20f*goal);
 if(raw<=-4.f || mean<=-4.f || measured<=-4.f ||
    raw>=goal+margin || excess>=margin ||
    (raw>goal && -m2.older>goal && mean>goal)){
  m2.load_ff=0.f;
  m2.missing_ms=end;
  return 0.f;
 }
 // A fresh same-direction tick and a positive 50 ms balance are both
 // required to learn load. Below 4 RPM keep the error term continuous.
 if(raw>0.f && measured>0.f && mean>0.f && m2.elapsed>=.029f &&
    mean*m2.elapsed>=.08f){
  float estimate=.65f*measured+.35f*mean;
  float deficit=limit(1.f-estimate/goal,0.f,1.f);
  float demand=M2_REV_ROLL_BASE+M2_LOAD_GAIN*deficit;
  float requested=fminf(M2_START_FF+.006f,demand);
  // Never restore an expired estimate by restarting the decay timer.
  float prior=m2.load_ff*limit((end-m2.missing_ms)/M2_LOAD_FADE_MS,0.f,1.f);
  if(raw>=goal || measured>=goal || mean>=goal) requested=fminf(prior,M2_REV_ROLL_BASE);
  m2.load_ff=fmaxf(requested,prior-.00035f*ms);
  m2.missing_ms=0.f;
 }else{
  m2.missing_ms=fminf(end,m2.missing_ms+ms);
 }
 float weight=limit(1.f-excess/margin,0.f,1.f);
 return weight*m2.load_ff*limit((end-m2.missing_ms)/M2_LOAD_FADE_MS,0.f,1.f);
}

static float m2_roll(float goal){
 static const float points[][2]=M2_REV_ROLL_POINTS;
 const unsigned n=sizeof points/sizeof points[0];
 for(unsigned j=1;j<n;j++){
  if(goal<=points[j][0]){
   float t=limit((goal-points[j-1][0])/(points[j][0]-points[j-1][0]),0.f,1.f);
   return points[j-1][1]+t*(points[j][1]-points[j-1][1]);
  }
 }
 return points[n-1][1];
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
 return PID_StepBalanced(i,target,rpm,moving,profile,dt,0.f);
}

float PID_StepBalanced(unsigned i,float target,float rpm,int moving,int profile,float dt,float side_weight){
 static const float gains[3][3]=PID_GAINS;
 if(i>=3) return 0;
 int forward=profile==FORWARD_RUN;
 if(forward) profile=1;
 SpeedLoop *s=&loops[i];
 if(!moving || fabsf(target)<0.5f || !isfinite(target) || !isfinite(rpm)){
  *s=(SpeedLoop){0};
  if(i==1) m2=(M2History){0};
  return 0;
 }
 if(!(dt>0.f && dt<=0.05f)) dt=CONTROL_MS*0.001f;
 float sign=target>0?1.f:-1.f, goal=fabsf(target);
 if(s->profile!=profile || target*s->target<=0){
  float elapsed=target*s->target>0.f ? s->age_ms : 0.f;
  *s=(SpeedLoop){0};
  s->age_ms=elapsed;
  s->rpm=rpm;
  if(i==1) m2=(M2History){.prev=rpm,.older=rpm};
 }
 float last=s->rpm;
 static const float short_gains[3][2]=SHORT_MOVE_GAINS;
 float mix=profile<3 ? limit((150.f-goal)/50.f,0.f,1.f) : 0.f;
 float feedback=rpm,mean=sign*rpm;
 int tune=i==1 && mix>0.f;
 if(i==1){
  // Encoder_Sample gives signed counts / elapsed time. Weighting by dt
  // reconstructs the net counts over the last five actual control periods.
  unsigned j=m2.pos;
  m2.sum+=rpm*dt-m2.area[j];
  m2.elapsed+=dt-m2.time[j];
  m2.area[j]=rpm*dt;
  m2.time[j]=dt;
  m2.pos=(j+1)%5;
  mean=sign*m2.sum/m2.elapsed;
  float median=limit(rpm,fminf(m2.prev,m2.older),fmaxf(m2.prev,m2.older));
  m2.older=m2.prev;
  m2.prev=rpm;
  feedback+=mix*(median-rpm);
  // A brief take-up of gear play is not sustained rotation.
  m2.moving_ms=(mean>=fmaxf(4.f,.55f*goal) && sign*median>=4.f && sign*rpm>0.f)
                ? fminf(80.f,m2.moving_ms+dt*1000.f) : 0.f;
  if(m2.moving_ms>=80.f || ((profile!=1 || goal>=36.f) && mean>=4.f && sign*median>=4.f))
   m2.launched=1;
 }
 s->rpm+=RPM_ALPHA*(feedback-last);
 float kp=gains[i][0]+mix*(short_gains[i][0]-gains[i][0]);
 float ki=gains[i][1]+mix*(short_gains[i][1]-gains[i][1]);
 // Drop stored drive on a substantial step down, including the boost floor.
 if(mix>0.f && goal<=0.75f*fabsf(s->target)){
  s->integral=fminf(0.f,s->integral);
  s->boost=s->slow_ms=s->tracking_ms=0.f;
  if(i==1) m2.assist=m2.load_ff=0.f;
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
  if(profile==1 && k==3) scale=M2_REVERSE_FF_SCALE;
  ff*=1.f-weight*(1.f-scale);
  // 低斜率区段限制到修正后的参考值，避免引入负斜率。
  if(goal<ref && scale<1.f){
   float unused;
   ff=fminf(ff,scale*feed(k,profile,ref,&unused));
  }
 }
 float cap=(profile==M1_BENCH_BASE || profile==M1_BENCH_TRACK) ? .15f : PWM_FULL;
 float err=goal-measured, ms=dt*1000.f;
 // Longitudinal M2/M3. Limit the first impulse before feedback arrives,
 // then leave full authority for a wheel that actually needs load torque.
 float follow=forward && (k==3 || k==4) ?
   limit((goal-40.f)/12.f,0.f,1.f)*limit((210.f-goal)/30.f,0.f,1.f) : 0.f;
 float launch_limit=.055f+.005f*fmaxf(0.f,s->age_ms-20.f);
 // Residual speed after a short stop is not evidence of a light load.
 // Keep the initial probe. If underspeed persists after the light-load
 // correction, unwind negative PI slowly without adding positive bias.
 if(follow>0.f && s->age_ms==0.f && raw>.30f*goal) s->rolling_start=1;
 int recovering=s->rolling_start && s->probe_cut && follow>0.f &&
   s->age_ms>=30.f && s->age_ms<180.f && raw>0.f &&
   fmaxf(raw,fmaxf(measured,sign*last))<.80f*goal;
 if(recovering && s->integral<0.f)
  s->integral=fminf(0.f,s->integral+follow*.0007f*ms);
 // Release the soft start early under load. Do not exceed the original duty.
 if(follow>0.f && s->age_ms>=20.f && s->age_ms<=40.f && !s->quick &&
    raw<.10f*goal && measured<.10f*goal)
  s->loaded_start=1;
 if(s->loaded_start) launch_limit=PWM_FULL;
 if(follow>0.f && !s->loaded_start && s->age_ms<=40.f &&
    raw>.30f*goal && sign*last>.05f*goal)
  s->quick=1;
 if(s->quick && !recovering && s->age_ms<=80.f && raw>.35f*goal)
  launch_limit=fminf(launch_limit,.065f);
 // Only M2 reverse in the longitudinal/diagonal mode. Taper back to
 // the existing law for tiny heading corrections and above the test band.
 int rev=i==1 && profile==1 && target<0.f;
 float band=rev ? limit((goal-7.f)/5.f,0,1)*limit((90.f-goal)/20.f,0,1) : 0.f;
 float low=band*limit((36.f-goal)/12.f,0,1);
 // M1 translation and M2 longitudinal follower only. A command refresh
 // does not reset age. Keep tiny corrections and the bench profiles intact.
 int loaded=(i==0 && (profile==1 || profile==2)) || (i==1 && profile==1);
 float blend=loaded ? limit((goal-7.f)/3.f,0,1)*limit((36.f-goal)/12.f,0,1) : 0.f;
 float window=LOW_START_HOLD_MS+LOW_START_FADE_MS;
 // Small ROS ramp commands must not consume the start window while the
 // wheel is still at rest. Once armed, count elapsed time continuously.
 int armed=s->age_ms>0.f || goal>=START_MIN_RPM || fabsf(rpm)>=4.f;
 float lead=armed ? limit((window-s->age_ms)/LOW_START_FADE_MS,0,1) : 0.f;
 float rolling_mix=i==1 ? blend*limit((s->age_ms-window)/M2_ROLL_BLEND_MS,0,1) : 0.f;
 if(armed) s->age_ms=fminf(window+M2_ROLL_BLEND_MS,s->age_ms+ms);
 if(blend>0.f){
  // Interpolate toward the measured low-speed rotation curve instead of
  // extrapolating the 20% translation measurement through the origin.
  float unused;
  float rolling=fmaxf(ff,feed(k,0,goal,&unused));
  if(!rev) ff+=blend*(rolling-ff);
  float max_start=i==0 ? M1_START_CAP : M2_START_CAP;
  cap=fminf(cap,max_start+(1.f-blend)*(.25f-max_start));
  float bound=.014f+(1.f-blend)*.010f;
  s->integral=limit(s->integral,-bound,bound);
 }
 if(rev){
  // Both filtered signals must confirm motion. A later dip must never
  // re-arm the launch duty. A stop, reversal or profile change resets it.
  float progress=limit((fminf(mean,measured)/goal-.30f)/.55f,0,1);
  m2.run_fraction=fmaxf(m2.run_fraction,progress);
 }
 if(band>0.f){
  float rolling=m2_roll(goal);
  float launch=rolling+limit((goal-24.f)/18.f,0,1)*fmaxf(0,ff-rolling);
  float scheduled=launch+(rolling-launch)*m2.run_fraction;
  ff+=band*(scheduled-ff);
 }
 if(blend>0.f){
  // Only compensate loaded rolling friction on verified forward progress.
  float progress=limit((fminf(mean,measured)-4.f)/4.f,0,1);
  float cruise=i==0 ? .125f : .11f;
  if(raw>0.f && (!rev || raw<goal) && measured<goal && mean<goal)
   ff+=blend*progress*limit((goal-measured)/(.35f*goal),0,1)*fmaxf(0.f,cruise-ff);
  float tracking=limit((fminf(measured,mean)/goal-.65f)/.35f,0,1);
  if(rev && goal<=24.f){
   // One or two counts of backlash at 10ms are below the 4 RPM
   // deadband. Do not latch "running" for the
   // entire start on a transient. The original time window still expires.
   if(raw<=-4.f || measured<=-4.f || mean<=-4.f ||
      raw>=goal || measured>=goal || mean>=goal) tracking=1.f;
  }else if(raw<0.f || measured<0.f || raw>=goal || measured>=goal ||
           (i==1 && m2.launched)) tracking=1.f;
  float launch=i==0 ? M1_START_FF : M2_START_FF;
  ff+=blend*lead*(1.f-tracking)*fmaxf(0.f,launch-ff);
 }
 if(rev && blend>0.f){
  float support=loaded_m2(goal,raw,measured,mean,ms);
  ff+=blend*fmaxf(0.f,support-ff);
 }else if(i==1 && blend>0.f){
  m2.load_ff=0.f;
  // A rolling wheel can lose nearly all its speed in a single telemetry
  // interval. Use the 10 ms filtered speed and the signed 50 ms average
  // to catch the decline before the wheel stops. Only use recent motion
  // in the requested direction; do not build torque on a stopped wheel.
  if(mean>=4.f && measured>=4.f && raw>0.f) m2.recent_ms=80.f;
  else m2.recent_ms=fmaxf(0.f,m2.recent_ms-ms);
  if(raw < -4.f || measured < -4.f) m2.recent_ms=0.f;
  if(rolling_mix>0.f && m2.recent_ms>0.f){
   float estimate=.65f*measured+.35f*mean;
   float lag=limit((goal-estimate)/(.50f*goal),0,1);
   float assist=limit(m2.recent_ms/60.f,0,1)*rolling_mix;
   float ref=M2_ROLL_BASE+(M2_ROLL_LAG-M2_ROLL_BASE)*lag;
   // Keep the normal overspeed and reversal cutbacks authoritative.
   float weight=limit((1.25f*goal-estimate)/(.25f*goal),0,1);
   ff+=assist*weight*fmaxf(0.f,ref-ff);
   if(estimate<.85f*goal && s->integral<0.f)
    s->integral*=1.f-assist*limit(ms/40.f,0,1);
  }
 }else if(i==1) m2.load_ff=0.f;
 // M3 rolling samples already include the old approach trim. Only trim
 // the fallback estimate, avoiding a second reduction of measured duty.
 float m3_mix=i==2 && profile==1 && target>0.f ?
   limit((goal-55.f)/10.f,0,1)*limit((115.f-goal)/20.f,0,1) : 0.f;
 if(m3_mix>0.f){
  float approach=limit((measured/goal-.55f)/.4f,0,1);
  float max_i=.012f*(1.f-approach);
  if(s->integral>max_i) s->integral-=m3_mix*(s->integral-max_i);
  ff*=1.f-.10f*m3_mix*approach;
 }
 ff=ground_feed(k,profile,goal,measured,mean,kp,ff,lead);
 // Keep the fitted launch duty referenced to the original Kp. Applying
 // the gain before ground_feed would subtract the extra P at standstill.
 if(profile==2 && side_weight>0.f && lead>0.f && err>0.f &&
    raw>=0.f && raw<goal && mean>=0.f && mean<goal){
  static const float scale[3]=SIDE_START_KP_SCALE;
  kp*=1.f+(scale[i]-1.f)*side_weight*lead;
 }
 if(band>0.f){
  // Limit low-speed friction feedforward when overspeed persists.
  // Requiring two fast samples keeps a single spike out of this term.
  float confirmed=fminf(mean,fminf(measured,fminf(raw,sign*m2.older)));
  ff*=1.f-.40f*low*limit((confirmed-goal)/(.5f*goal),0.f,1.f);
  // Bound stored PI corrections as well.
  float bound=.014f*low+.024f*(band-low)+(1.f-band)*PWM_FULL;
  s->integral=limit(s->integral,-bound,bound);
  ki*=1.f-.45f*band;
 }
 // 起步或中途失速时抬高输出下限。微调与明显反向反馈不额外加力。
 if(profile==M1_LINE_TRIM || goal<START_MIN_RPM || measured>=goal || raw>=goal || raw < -8.f || measured < -8.f){
  s->slow_ms=s->boost=0;
 }else if(blend>=1.f || (rev && goal<=70.f)){
  s->slow_ms=s->boost=0;
 }else if(tune && m2.launched){
  s->slow_ms=0;
  s->boost=fmaxf(0.f,s->boost-(start+.05f)*ms/BOOST_RELEASE_MS);
 }else if(measured<0.3f*goal || (s->boost>0 && measured<0.7f*goal)){
  s->slow_ms=fminf(BOOST_DELAY_MS,s->slow_ms+ms);
  if(s->slow_ms>=BOOST_DELAY_MS){
   float floor=start*(1.f-blend);
   float top=fminf(cap,(start+0.05f)*(1.f-blend));
   s->boost=fminf(top,fmaxf(floor,s->boost)+(top-floor)*ms/BOOST_RAMP_MS*limit(err/goal,0,1));
  }
 }else{
  s->slow_ms=0;
  s->boost=fmaxf(0,s->boost-cap*ms/BOOST_RELEASE_MS);
 }
 if(rev && goal>70.f && goal<90.f)
  s->boost=fminf(s->boost,(start+.05f)*(goal-70.f)/20.f);
 // 输出按目标方向计算，超速时卸力，避免 PID 反打方向脚。
 // 先消除加速期间积累的正积分，再按超调幅度降低输出上限。
 // 只比较目标和测量值，不根据固定 RPM 断开驱动。
 float margin=fmaxf(8.f,0.12f*goal);
 // For M1 steering about a zero wheel target, use the linear part of
 // feed(), without start/boost floors. Taper PI authority through zero.
 if(profile==M1_LINE_TRIM){
  cap=fminf(cap,goal*.006f);
  s->integral=limit(s->integral,-cap,cap);
 }
 float excess=fminf(raw,measured)-goal-margin;
 if(tune){
  // A single low sample cannot immediately reapply drive on overspeed.
  excess=fmaxf(excess,fminf(mean,measured)-goal-margin);
  // Two consecutive fast samples can shed drive before the EWMA catches up.
  excess=fmaxf(excess,fminf(raw,sign*m2.older)-goal-margin);
  if(raw>=goal || mean>=goal){
   s->boost=0;
   s->integral=fminf(0.f,s->integral);
  }
 }
 if(excess>0.f){
  s->integral=fminf(0.f,s->integral);
  float span=fmaxf(25.f,0.45f*goal);
  cap=fminf(cap,ff*limit(1.f-excess/span,0.f,1.f));
 }
 float base=ff+kp*err-gains[i][2]*sign*(s->rpm-last)/dt;
 // Only a quick response during the low-duty probe qualifies. Transfer
 // to a lower feedforward via the PI state so the cap can expire smoothly.
 if(follow>0.f && s->quick && !recovering && s->age_ms<=90.f && raw>.75f*goal &&
    sign*last>.20f*goal){
  float light=.025f+.0003f*goal;
  float cut=follow*fmaxf(0.f,ff+s->integral-light);
  if(cut>0.f) s->probe_cut=1;
  s->integral-=cut;
 }
 if(i==0 && profile!=M1_BENCH_BASE) base+=m1_tracking(s,goal,raw,measured,ms);
 // 积分可补足前馈和满幅之间的差额。饱和时只允许朝退出饱和的方向积分。
 float u=base+s->integral;
 float delta=ki*err*dt;
 // A loaded feedforward estimate persists after a wheel loses load.
 // Shed it faster only on confirmed overspeed, never from a lone spike.
 float fast=fminf(raw,fminf(measured,sign*last))-goal;
 if(follow>0.f && fast>.08f*goal && delta<0.f){
  float weight=follow*limit((fast/goal-.08f)/.22f,0.f,1.f);
  delta-=weight*fminf(.012f,3.f*ki*fast*dt);
 }
 // Let ROS make small path corrections without accumulating every pulse
 // of encoder quantization in the low-speed wheel integrator.
 if((profile==1 || profile==2) && goal>=START_MIN_RPM && goal<=100.f)
  delta*=limit((fabsf(err)/goal-.08f)/.08f,0.f,1.f);
 if(m3_mix>0.f && delta>0.f) delta*=1.f-m3_mix*limit(measured/goal,0,1);
 int advancing=raw>0.f && mean>0.f && measured>0.f;
 if((blend>0.f || ((profile==1 || profile==2) && goal<=100.f)) &&
    delta>0.f && !advancing) delta=0.f;
 if(tune && delta>0.f){
  float weight=limit((goal-fmaxf(mean,raw))/(.25f*goal),0.f,1.f);
  delta*=1.f-mix*(1.f-weight);
  // No blind integral ramp on a stopped or wrongly turning wheel.
  if(band>0.f && !advancing) delta=0.f;
  else if(band>0.f) delta*=1.f-(band-low)*(1.f-m2.run_fraction);
 }
 if(err>0.f && u<cap)
  s->integral=fminf(PWM_FULL,s->integral+fminf(delta,cap-u));
 else if(err<0.f && u>0.f)
  s->integral=fmaxf(-PWM_FULL,s->integral+fmaxf(delta,-u));
 float duty=limit(base+s->integral,fminf(s->boost,cap),cap);
 if(rev) duty=m2_start_assist(goal,raw,measured,mean,s->age_ms,ms,duty);
 if(follow>0.f && launch_limit<duty)
  duty-=follow*(duty-launch_limit);
 return sign*duty;
}
