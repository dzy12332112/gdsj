#include "main.h"
#include "config.h"
#include "chassis.h"
#include "motor.h"
#include "mpu6050.h"
#include "encoder.h"
#include "pid.h"
#include "stop_feedback.h"
#include <math.h>
static float tx[3],ty[3];
static const float to_rpm=60.f/(6.283185307f*WHEEL_R);
static Report data;
static Twist area;
static float elapsed;
static volatile Twist cmd;
static volatile uint32_t last_velocity;
static volatile int expired;
static uint32_t start;
static volatile uint8_t ready,ros,test_done;
// Only the timed M1 RPM comparison remains. Every output uses PID_Step.
static volatile int m1_target,m1_profile;
static volatile unsigned quiet_ticks;

// The control ISR counts consecutive valid samples. Never infer standstill
// from the last UART command alone, or from elapsed time with no wheel samples.
int Chassis_StillForIMU(void){
 return quiet_ticks*CONTROL_MS>=IMU_QUIET_MS && !cmd.x && !cmd.y && !cmd.w && !m1_target;
}
static volatile uint32_t m1_start;

int Chassis_M1Test(int rpm,int compensated){
 if(rpm!=250 && rpm!=-250 && rpm!=350 && rpm!=-350) return 0;
 int accepted=0;
 __disable_irq();
 if(ready && !data.fault && !expired && !m1_target &&
    !cmd.x && !cmd.y && !cmd.w && !data.duty[0] && !data.duty[1] && !data.duty[2] &&
    fabsf(data.rpm[0])<4 && fabsf(data.rpm[1])<4 && fabsf(data.rpm[2])<4){
  ros=1;
  m1_profile=compensated ? M1_BENCH_TRACK : M1_BENCH_BASE;
  for(int i=0;i<3;i++) data.pulse_peak[i]=0;
  m1_start=HAL_GetTick();
  m1_target=rpm;
  quiet_ticks=0;
  accepted=1;
 }
 __enable_irq();
 return accepted;
}
void Chassis_Init(void){
 for(unsigned i=0;i<3;i++){
  float a=(ANGLE_DEG+WHEEL_STEP_DEG*i)*0.01745329252f;
  tx[i]=-sinf(a); ty[i]=cosf(a);
 }
 Encoder_Init();
 Motor_Init();
 start=HAL_GetTick();
 ready=1;
}
// 主循环提交完整帧，避免中断看到半个指令
int Chassis_Command(Twist v){
 return Chassis_CommandAt(v,HAL_GetTick());
}
int Chassis_Expired(void){return expired;}
static void check_velocity(uint32_t now){
 if((cmd.x || cmd.y || cmd.w) && now-last_velocity>=CMD_TIMEOUT_MS){
  cmd=(Twist){0};
  expired=1;
 }
}
int Chassis_CommandAt(Twist v,uint32_t received){
 if(!isfinite(v.x) || !isfinite(v.y) || !isfinite(v.w)) return 0;
 int stop=!v.x && !v.y && !v.w;
 __disable_irq();
 uint32_t now=HAL_GetTick();
 check_velocity(now);
 int fresh=now-received<CMD_TIMEOUT_MS;
 int accepted=stop || (ready && fresh && !data.fault && !expired);
 if(accepted){
  if(!stop) quiet_ticks=0;
  m1_target=0;
  if(stop && fresh) expired=0;
  last_velocity=received;
  cmd=v;
  ros=1;
 }
 __enable_irq();
 return accepted;
}
Report Chassis_Report(void){
 __disable_irq();
 Report r=data;
 __enable_irq();
 return r;
}
// The serial stream runs slower than the wheel loop. Average ALL samples
// since the last transmit opportunity, leaving instantaneous feedback intact.
Report Chassis_OdomReport(void){
 __disable_irq();
 Report r=data;
 Twist sum=area;
 float seconds=elapsed;
 area=(Twist){0};
 elapsed=0;
 __enable_irq();
 if(seconds>0.f && seconds<.25f)
  r.actual=(Twist){sum.x/seconds,sum.y/seconds,sum.w/seconds};
 return r;
}
// 以复位时的车头为X正向、左侧为Y正向，目标点不随停车误差漂移。
static Twist point_test(uint32_t now){
 static const float goal[4][2]={{TEST_X_M,0},{0,0},{0,TEST_Y_M},{0,0}};
 static unsigned step,started;
 if(!started){
  if(now-start<TEST_WAIT_MS) return (Twist){0,0,0};
  started=1;
 }
 // 到达中间点立即切换下一目标，四段全部完成后结束任务。
 float ex=goal[step][0]-data.pos_x;
 float ey=goal[step][1]-data.pos_y;
 if(fabsf(ex)<=POINT_TOL_M && fabsf(ey)<=POINT_TOL_M){
  if(++step==4){
   test_done=1;
   return (Twist){0,0,0};
  }
  ex=goal[step][0]-data.pos_x;
  ey=goal[step][1]-data.pos_y;
 }
 if(fabsf(ex)<=POINT_TOL_M) ex=0;
 if(fabsf(ey)<=POINT_TOL_M) ey=0;
 // 仅在可选的四段定位中按位置误差给速。
 float vx=POINT_KP*ex;
 float vy=POINT_KP*ey;
 // 把初始坐标系速度转回车体坐标系，再交给三轮速度闭环。
 float c=cosf(data.yaw), sn=sinf(data.yaw);
 float wz=-HEADING_KP*data.yaw;
 return (Twist){c*vx+sn*vy,-sn*vx+c*vy,wz};
}

static Twist command(uint32_t now){
 if(ros){
  check_velocity(now);
  return cmd;
 }
 if(BOOT_TEST && !test_done) return point_test(now);
 return (Twist){0,0,0};
}
// 保留三轮的原始目标值。各轮的闭环输出在 PWM 全量程处饱和。
static void inverse(Twist v,float rpm[3]){
 for(int i=0;i<3;i++)
  rpm[i]=(tx[i]*v.x+ty[i]*v.y+BASE_R*v.w)*to_rpm;
}
static Twist forward(const float rpm[3]){
 Twist v={0};
 for(int i=0;i<3;i++){
  float u=rpm[i]/to_rpm;
  v.x+=2.f*tx[i]*u/3.f;
  v.y+=2.f*ty[i]*u/3.f;
  v.w+=u/(3.f*BASE_R);
 }
 return v;
}

static float clip(float x,float bound){
 return fminf(bound,fmaxf(-bound,x));
}

// Continuous blend from diagonal (0) to lateral (1). The measured
// x/y coupling concerns lateral travel, not pure rotation or forward.
static float lateral_mix(Twist v){
 float y=fabsf(v.y);
 if(y<=fabsf(v.x)) return 0.f;
 return fminf(1.f,2.f*(y-fabsf(v.x))/y);
}

typedef struct {
 float ux,uy,heading,cross,rate,age,idle,bias;
 float side_ms,lead_deg;
 unsigned gyro,straight;
} Tracking;
static Tracking track;

// Compare signed progress against the preceding interval's target, never
// against the next ramp step. Exclude stationary wheels and small trims.
typedef struct {
 float previous[3],progress[3],age;
 unsigned samples[3];
} Response;
static Response response;
static void balance_response(Twist v,int enabled,float dt,float cut[3]){
 if(!enabled || !(dt>0.f && dt<=.05f)){
  response=(Response){0};
  return;
 }
 float peak=0.f;
 for(int i=0;i<3;i++){
  peak=fmaxf(peak,fabsf(data.target[i]));
  if(data.target[i]*response.previous[i]<0.f &&
     fabsf(data.target[i])>=20.f && fabsf(response.previous[i])>=20.f)
   response=(Response){0};
 }
 float slow=1.2f,threshold=fmaxf(20.f,.30f*peak);
 unsigned active=0;
 for(int i=0;i<3;i++){
  float prev=response.previous[i],goal=data.target[i];
  response.previous[i]=goal;
  if((i==0 && !v.y && !v.w) || fabsf(goal)<threshold ||
     fabsf(prev)<20.f || prev*goal<=0.f){
   response.progress[i]=0.f;
   response.samples[i]=0;
   continue;
  }
  float ratio=fminf(1.2f,fmaxf(0.f,data.rpm[i]/prev));
  response.progress[i]+=dt/(.035f+dt)*(ratio-response.progress[i]);
  if(response.samples[i]<4) response.samples[i]++;
  if(response.samples[i]>=4){
   slow=fminf(slow,response.progress[i]);
   active++;
  }
 }
 response.age=fminf(.35f,response.age+dt);
 if(active<2 || response.age>=.35f) return;
 float fade=fminf(1.f,(.35f-response.age)/.12f);
 for(int i=0;i<3;i++){
  if(response.samples[i]<4 || data.rpm[i]/data.target[i]<=slow+.08f) continue;
  float gap=response.progress[i]-slow-.08f;
  cut[i]=fade*fminf(.18f,fmaxf(0.f,.55f*gap));
 }
}

// Latch until a hardware reset. Zero commands and keyboard repeats must
// not restart a motor whose encoder has stopped reporting useful travel.
static void check_response(float dt){
 static float duration[3],travel[3];
 static int direction[3];
 for(int i=0;i<3 && !data.fault;i++){
  float target=data.target[i];
  int sign=target>0.f?1:-1;
  if(sign!=direction[i] || fabsf(target)<40.f || sign*data.duty[i]<.20f){
   duration[i]=travel[i]=0.f;
   direction[i]=sign;
  }
  if(fabsf(target)<40.f || sign*data.duty[i]<.20f) continue;
  duration[i]+=dt;
  travel[i]+=sign*data.rpm[i]*dt;
  if(duration[i]>=.299f){
   if(travel[i]<4.f*duration[i]) data.fault=4U+i;
   duration[i]=travel[i]=0.f;
  }
 }
}

// During a tap, even a small forward trim splits M2/M3 in both directions.
// Yaw adds the same RPM to both, so keep that loop active throughout.
static float side_steer(float steer,float uy,float dt,float *cut){
 float ms=track.side_ms;
 track.side_ms=fminf(SIDE_EQUAL_MS+SIDE_STEER_RAMP_MS,ms+1000.f*dt);
 if(ms>=SIDE_EQUAL_MS)
  return steer*((ms-SIDE_EQUAL_MS)/SIDE_STEER_RAMP_MS);
 // The first sample predates the command. Signed RPM * seconds * 6 is
 // net wheel angle in degrees, already scaled for each encoder's CPR.
 // Positive lead means M2 is ahead, negative means M3 is ahead.
 if(ms>0.f)
  track.lead_deg-=uy*(data.rpm[1]-data.rpm[2])*dt*6.f;
 float gap=track.lead_deg-clip(track.lead_deg,SIDE_LEAD_DEADBAND_DEG);
 float fade=fminf(1.f,(SIDE_EQUAL_MS-ms)/LOW_START_FADE_MS);
 *cut=fade*clip(gap*SIDE_LEAD_CUT_PER_DEG,SIDE_LEAD_MAX_CUT);
 return 0.f;
}

// Integrate the same reference line while the wheels coast under zero PWM.
// A new direction, timeout or invalid IMU discards the reference.
static void integrate_line(float ux,float uy,Twist measured,float dt){
 track.heading=clip(track.heading-measured.w*dt,.35f);
 float normal=ux*measured.y-uy*measured.x;
 float along=ux*measured.x+uy*measured.y;
 track.cross=clip(track.cross+dt*(cosf(track.heading)*normal+
                                 sinf(track.heading)*along),.05f);
}

// Wire axes are all the negatives of ROS axes. Thus requested minus
// measured wire yaw is the physical CCW heading error, while BOTH planar
// vectors are negated and their cross product keeps its sign.
static Twist track_twist(Twist v,Twist measured,float dt,float *side_cut){
 float speed=sqrtf(v.x*v.x+v.y*v.y);
 float spin=BASE_R*fabsf(v.w);
 unsigned gyro=data.imu==IMU_OK;
 int pure_side=!v.x && v.y && !v.w;
 // A new tap must not inherit the previous tap's travel or steering,
 // even if the heading reference survives a keyboard repeat gap.
 if(!pure_side) track.side_ms=track.lead_deg=0.f;
 // A zero packet ALWAYS removes drive. Preserve only the reference during
 // keyboard repeat gaps. Track rotation while coasting, never command it.
 if(!v.x && !v.y && !v.w && ros && !m1_target && track.straight &&
    gyro && track.gyro && dt>0.f && dt<=.05f && track.idle+dt<.55f){
  track.idle+=dt;
  integrate_line(track.ux,track.uy,measured,dt);
  track.rate=0.f;
  if(track.idle>.10f) track.age=track.bias=0.f;
  return v;
 }
 // Do not straddle the 0.05 m/s command bin after V-frame rounding.
 if(speed<=.04f || spin>=speed || !ros || m1_target || !(dt>0.f && dt<=.05f)){
  track=(Tracking){0};
  return v;
 }
 float ux=v.x/speed,uy=v.y/speed;
 float dot=track.ux*ux+track.uy*uy;
 int fresh=dot<.94f || (track.idle>0.f && (dot<.999f || v.w!=0.f));
 if(fresh) track=(Tracking){0};
 track.idle=0.f;
 track.straight=v.w==0.f;
 if(track.gyro!=gyro){
  track.heading=track.cross=track.rate=track.bias=0.f;
 }
 track.gyro=gyro;
 track.ux=ux;
 track.uy=uy;
 // Never lock an old heading over a turn requested by the planner.
 // Curves track angular velocity, not a fixed world-frame orientation.
 if(v.w!=0.f){
  track.heading=track.cross=track.bias=0.f;
  track.age=.35f;
 }else if(gyro && !fresh){
  integrate_line(ux,uy,measured,dt);
 }
 // A rising command gets at most 200 ms of launch shaping. The envelope
 // is continuous above the 0.50 m/s calibration point as well.
 if(track.age<.20f && speed>.20f)
  speed=fminf(speed,.20f+fmaxf(.30f,speed-.20f)*track.age/.20f);
 float blend=fminf(1.f,(speed-.04f)/.009f);
 float side=lateral_mix(v)*blend;
 float rate_error=gyro ? v.w-measured.w : 0.f;
 track.rate+=dt/(.03f+dt)*(rate_error-track.rate);
 // Learn a bounded yaw bias only during sustained rolling. No integral
 // growth on launch, a stationary vehicle or a saturated correction.
 float feedback=TRACK_HEADING_KP*track.heading+TRACK_RATE_KP*track.rate;
 float authority=fminf(.6f,1.25f*speed);
 if(gyro && track.straight && track.age>=.25f &&
    ux*measured.x+uy*measured.y>.35f*speed &&
    (fabsf(feedback+track.bias)<authority || track.heading*(feedback+track.bias)<0.f))
  track.bias=clip(track.bias+1.8f*track.heading*dt,.16f);
 float trim=feedback+track.bias;
 // Lateral launch: bias the two followers until the wheels are rolling.
 if(gyro && side>0.f && uy*track.heading<=.01f && uy*measured.w>=-.05f)
  trim+=uy*side*fminf(.18f,.45f*speed)*fmaxf(0.f,1.f-track.age/.35f);
 if(v.w!=0.f){
  // No command angle reversal or abrupt correction on a programmed arc.
  trim=clip(trim,.4f*fabsf(v.w))*(1.f-spin/speed);
 }
 v.w+=blend*clip(trim,authority);
 float cross=clip(-TRACK_CROSS_KP*track.cross,fminf(.05f,.13f*speed));
 float steer=blend*clip(atan2f(cross,speed)-track.heading,.16f)-atanf(side*TRACK_SIDE_SHEAR);
 if(pure_side) steer=side_steer(steer,uy,dt,side_cut);
 float c=cosf(steer),s=sinf(steer);
 track.age=fminf(.35f,track.age+dt);
 return (Twist){speed*(ux*c-uy*s),speed*(uy*c+ux*s),v.w};
}
// Keep the feedforward selection stable around diagonal ROS commands.
// This does not change the twist or the wheel speed targets.
static int motion_profile(Twist v,int moving){
 static int previous=-1;
 if(!moving){ previous=-1; return 0; }
 float x=fabsf(v.x), y=fabsf(v.y), spin=BASE_R*fabsf(v.w);
 float ratio=previous<0 ? 1.f : (previous==0 ? 1.08f : .92f);
 if(x*x+y*y<=spin*spin*ratio*ratio) previous=0;
 else if(previous==2 && y>.92f*x) previous=2;
 else previous=y>(previous==1 ? 1.08f : 1.f)*x ? 2 : 1;
 return previous;
}
// 平移取编码器，航向优先取陀螺仪，失效时回退轮速角速度。用周期中点航向将车体速度转到初始坐标系。
static void update_pose(float dt){
 const float da=data.actual.w*dt;
 const float mid=data.yaw+0.5f*da;
 const float cs=cosf(mid), sn=sinf(mid);
 data.pos_x+=(cs*data.actual.x-sn*data.actual.y)*dt;
 data.pos_y+=(sn*data.actual.x+cs*data.actual.y)*dt;
 data.yaw+=da;
 if(data.yaw>3.14159265f) data.yaw-=6.28318531f;
 else if(data.yaw< -3.14159265f) data.yaw+=6.28318531f;
}
// 比较纠偏后的各轮目标达成率，不能比较 RPM 绝对值。
// 当 M1 已落后于两从轮平均值，或 M2 已领先 M1 时，逐渐退出起步偏置。
static float side_start_weight(Twist v,int profile){
 if(profile!=2 || v.x!=0.f || v.w!=0.f) return 0.f;
 for(int i=0;i<3;i++) if(fabsf(data.target[i])<START_MIN_RPM) return 0.f;
 float a=data.rpm[0]/data.target[0], b=data.rpm[1]/data.target[1], c=data.rpm[2]/data.target[2];
 float ahead=fmaxf(b,.5f*(b+c))-a;
 return fminf(1.f,fmaxf(0.f,1.f-ahead/SIDE_PROGRESS_GAP));
}
// A lower speed request or a rolling restart can leave the wheel faster
// than its new setpoint. Only remove drive. Never command reverse torque.
static int coast_wheel(int i,float goal,float rpm,float dt,int enabled){
 static float previous[3],left[3];
 float old=previous[i];
 previous[i]=enabled?goal:0.f;
 if(!enabled || !(dt>=.005f && dt<=.015f) || fabsf(goal)<10.f){
  left[i]=0.f;
  return 0;
 }
 float speed=goal>0.f?rpm:-rpm;
 float target=fabsf(goal);
 if(old*goal<=0.f || fabsf(old)-target>=fmaxf(8.f,.08f*fabsf(old)))
  left[i]=.20f;
 if(speed<=target+3.f) left[i]=0.f;
 if(left[i]<=0.f) return 0;
 left[i]-=dt;
 return speed>target+fmaxf(4.f,.05f*target);
}

// 由1ms SysTick分频，串口格式化与发送不在此处执行
void Chassis_Tick(void){
 static unsigned ticks;
 if(!ready || ++ticks<CONTROL_MS) return;
 ticks=0;
 uint32_t now=HAL_GetTick();
 float dt=Encoder_Sample(data.rpm,data.count);
 data.m1_pulses=Encoder_M1Pulses();
 data.m2_pulses=Encoder_M2Pulses();
 data.m2_dir_edges=Encoder_M2DirectionEdges();
 data.dt_us=(uint32_t)(dt*1000000.f+0.5f);
 data.sample_us+=data.dt_us;
 for(int i=0;i<3;i++){
  data.total[i]+=(uint32_t)data.count[i];
 }
 data.imu=MPU6050_ReadZ(now,&data.gyro_z);
 // For this three-wheel layout the sum of wheel speeds is 3*R*yaw_rate.
 // Only classify an isolated M1 outlier with corroborating rear wheels.
 // No estimated speed is ever fed to the wheel PID or used to prove rest.
 static unsigned bad_m1;
 float predicted=3.f*BASE_R*data.gyro_z*to_rpm-data.rpm[1]-data.rpm[2];
 int reject=data.imu==IMU_OK && fabsf(data.rpm[0])>600.f &&
            fabsf(data.rpm[0]-predicted)>450.f &&
            fabsf(data.rpm[0])>1.75f*fmaxf(fabsf(data.rpm[1]),fabsf(data.rpm[2])) &&
            fabsf(predicted)<500.f;
 if(reject){
  float wheels[3]={predicted,data.rpm[1],data.rpm[2]};
  data.actual=forward(wheels);
  data.m1_rejected++;
  m1_target=0;
  if(++bad_m1>=3U){
   cmd=(Twist){0};
   expired=1; // fresh zero required before accepting motion again
  }
 }else{
  bad_m1=0;
  data.actual=forward(data.rpm);
 }
 data.actual.x-=TRACK_SIDE_SHEAR*lateral_mix(data.actual)*data.actual.y;
 if(data.imu==IMU_OK) data.actual.w=data.gyro_z;
 area.x+=data.actual.x*dt;
 area.y+=data.actual.y*dt;
 area.w+=data.actual.w*dt;
 elapsed+=dt;
 update_pose(dt);
 if(m1_target){
  for(int i=0;i<3;i++)
   data.pulse_peak[i]=fmaxf(data.pulse_peak[i],fabsf(data.rpm[i]));
  if(now-m1_start>=600U) m1_target=0;
 }
 // A rejected spike must not satisfy or trip the signed progress test.
 // The zero target below resets that window on the next valid sample.
 if(!reject) check_response(dt);
 if(data.fault){
  cmd=(Twist){0};
  m1_target=0;
 }
 Twist v=(data.fault || reject) ? (Twist){0} : command(now);
 if(expired || data.fault || reject) track=(Tracking){0};
 int moving=(v.x!=0.f || v.y!=0.f || v.w!=0.f);
 int profile=motion_profile(v,moving);
 float side_cut=0.f;
 Twist tracked=track_twist(v,data.actual,dt,&side_cut);
 inverse(tracked,data.target);
 if(m1_target){
  profile=m1_profile;
  data.target[0]=(float)m1_target;
  data.target[1]=data.target[2]=0.f;
  moving=1;
 }
 float side_weight=side_start_weight(v,profile);
 int forward_run=profile==1 && v.x<=-.40f && !v.y && !v.w;
 float cuts[3]={0};
 balance_response(v,moving && !m1_target && ros &&
                  ((!v.w && hypotf(v.x,v.y)>=.15f) || (!v.x && !v.y && v.w)),dt,cuts);
 static unsigned still[3];
 data.rolling=0;
 for(int i=0;i<3;i++){
  if(!moving) data.target[i]=0.f;
  // ROS 给定车体速度，逆运动学给出目标轮速，编码器反馈修正 PWM。
  // During longitudinal motion M1 is nominally stationary. A few RPM
  // from yaw correction must not trigger a loaded launch on each crossing.
  float correction=fabsf(v.y)+BASE_R*fabsf(v.w);
  int trim=i==0 && profile==1 && correction<=fminf(.04f,.08f*fabsf(v.x));
  int run=i>0 && forward_run;
  int coast=coast_wheel(i,data.target[i],data.rpm[i],dt,moving && ros && !m1_target);
  float duty=PID_StepBalanced(i,data.target[i],data.rpm[i],moving,
                             trim ? M1_LINE_TRIM : run ? FORWARD_RUN : profile,dt,side_weight);
  if(coast) duty=0.f;
  float reduction=cuts[i];
  // Only ease the leading follower while it is advancing. Never boost
  // the other motor, reverse the drive, or continue after a zero command.
  if(((i==1 && side_cut>0.f) || (i==2 && side_cut<0.f)) &&
     fabsf(data.target[i])>=START_MIN_RPM && data.rpm[i]*data.target[i]>0.f)
   reduction=fmaxf(reduction,fabsf(side_cut));
  // M1 was already at 75% while the other two wheels were taking up
  // slack on a loaded strafe. Reduce the leading wheel, never boost a laggard.
  if(i==0 && side_weight>0.f && track.age<.35f && data.imu==IMU_OK &&
     v.y*data.actual.w>0.f){
   float lead=data.rpm[0]/data.target[0]-
              .5f*(data.rpm[1]/data.target[1]+data.rpm[2]/data.target[2]);
   float cut=fminf(.22f,fmaxf(0.f,.65f*(lead-.10f)));
   reduction=fmaxf(reduction,cut*fminf(1.f,(.35f-track.age)/.10f));
  }
  data.duty[i]=Motor_Set(i,duty*(1.f-reduction));
  data.ccr[i]=Motor_ReadPermille(i);
  if(moving || data.ccr[i] || !(dt>=.005f && dt<=.015f) || !(fabsf(data.rpm[i])<4.f))
   still[i]=0;
  else if(still[i]<5) still[i]++;
  if(!moving && still[i]<5) data.rolling|=1U<<i;
 }
 int quiet=!moving && dt>=.005f && dt<=.015f;
 for(int i=0;i<3;i++)
  quiet=quiet && !data.target[i] && !data.duty[i] && !data.ccr[i] && fabsf(data.rpm[i])<4.f;
 if(!quiet) quiet_ticks=0;
 else if(quiet_ticks*CONTROL_MS<IMU_QUIET_MS) quiet_ticks++;
 static StopFeedback monitor;
 int valid=ros && !m1_target && !expired && now-last_velocity<CMD_TIMEOUT_MS &&
           data.imu==IMU_OK && dt>=.005f && dt<=.015f;
 for(int i=0;i<3;i++)
  if(data.ccr[i]==2000 || (!moving && (data.duty[i] || data.ccr[i]))) valid=0;
 StopFeedback_Step(&monitor,now,valid,v.x,v.y,v.w,data.rpm,data.gyro_z,data.stop_demand);
}
