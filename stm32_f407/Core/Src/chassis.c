#include "main.h"
#include "config.h"
#include "chassis.h"
#include "motor.h"
#include "mpu6050.h"
#include "encoder.h"
#include "pid.h"
#include <math.h>
static float tx[3],ty[3];
static const float to_rpm=60.f/(6.283185307f*WHEEL_R);
static Report data;
static Twist cmd;
static uint32_t last_velocity_ms;
static uint32_t start;
static volatile uint8_t ready,ros,test_done;

static volatile int wire_dir;
static volatile uint32_t wire_start;
static volatile float wire_pwm[3];
static volatile unsigned wire_ms;
static volatile int m1_target,m1_profile;
static unsigned m1_quiet;
static void start_pulse(float a,float b,float c,unsigned ms,int rpm,int profile){
 __disable_irq();
 if(!PWM_BENCH_TEST && ready && !wire_dir && data.imu!=IMU_CAL && !data.fault &&
    !cmd.x && !cmd.y && !cmd.w && !data.duty[0] && !data.duty[1] && !data.duty[2] &&
    fabsf(data.rpm[0])<4 && fabsf(data.rpm[1])<4 && fabsf(data.rpm[2])<4){
  ros=1;
  wire_pwm[0]=a; wire_pwm[1]=b; wire_pwm[2]=c;
  wire_ms=ms;
  m1_target=rpm;
  m1_profile=profile;
  m1_quiet=0;
  for(int i=0;i<3;i++) data.pulse_peak[i]=0;
  wire_start=HAL_GetTick();
  wire_dir=1;
 }
 __enable_irq();
}
static void pulse(float a,float b,float c,unsigned ms){
 start_pulse(a,b,c,ms,0,0);
}
void Chassis_M1Test(int rpm,int compensated){
 if(rpm!=250 && rpm!=-250 && rpm!=350 && rpm!=-350) return;
 start_pulse(0,0,0,600U,rpm,compensated ? M1_BENCH_TRACK : M1_BENCH_BASE);
}
void Chassis_WireTest(int direction,unsigned percent){
 if((direction!=1 && direction!=-1) || percent<1 || percent>100) return;
 float d=direction*(percent/100.f);
 pulse(d,d,d,WIRE_TEST_MS);
}
// 单轮架空短测，单位千分之一。共用原有静止检查、零速取消和独立定时。
void Chassis_LiftedTest(unsigned motor,int permille,int extended){
 if(motor>=3 || !permille || permille < -1000 || permille > 1000) return;
 float u[3]={0};
 u[motor]=permille/1000.f;
 pulse(u[0],u[1],u[2],extended ? 600U : GROUND_TEST_MS);
}
// 前后、左右、逆时针/顺时针。使用本车上1、右下2、左下3的轮序。
// 这里给出开环占空比比例，实际轮速由编码器测得。
void Chassis_GroundTest(char action,unsigned percent){
 if(percent<1 || percent>100) return;
 float d=percent/100.f;
 switch(action){
 case 'F':pulse(0,d,-d,GROUND_TEST_MS);break;
 case 'B':pulse(0,-d,d,GROUND_TEST_MS);break;
 case 'L':pulse(d,-d/2,-d/2,GROUND_TEST_MS);break;
 case 'R':pulse(-d,d/2,d/2,GROUND_TEST_MS);break;
 case 'A':pulse(d,d,d,GROUND_TEST_MS);break;
 case 'C':pulse(-d,-d,-d,GROUND_TEST_MS);break;
 }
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
void Chassis_Command(Twist v){
 __disable_irq();
 if(PWM_BENCH_TEST){
  // 台架测试只接受显式零速取消，不允许其他速度指令接管。
  if(v.x==0.f && v.y==0.f && v.w==0.f) test_done=1;
 }else{
  if(wire_dir && !v.x && !v.y && !v.w) wire_dir=0;
  if(!wire_dir && !WIRE_TEST_ONLY){
   cmd=v;
   last_velocity_ms=HAL_GetTick();
   data.expired=0;
   ros=1;
  }
 }
 __enable_irq();
}
Report Chassis_Report(void){
 __disable_irq();
 Report r=data;
 __enable_irq();
 return r;
}
// 以复位时的车头为X正向、左侧为Y正向，目标点不随停车误差漂移。
static Twist point_test(uint32_t now){
 static const float goal[4][2]={{TEST_X_M,0},{0,0},{0,TEST_Y_M},{0,0}};
 static unsigned step,started;
 static uint32_t segment_start;
 if(!started){
  if(now-start<TEST_WAIT_MS) return (Twist){0,0,0};
  started=1;
  segment_start=now;
 }
 // 到达中间点立即切换下一目标，四段全部完成后结束任务。
 float ex=goal[step][0]-data.pos_x;
 float ey=goal[step][1]-data.pos_y;
 if(fabsf(ex)<=POINT_TOL_M && fabsf(ey)<=POINT_TOL_M){
  if(++step==4){
   test_done=1;
   return (Twist){0,0,0};
  }
  segment_start=now;
  ex=goal[step][0]-data.pos_x;
  ey=goal[step][1]-data.pos_y;
 }
 // 只上报状态，不干预速度输出。
 if(!data.fault && now-segment_start>=POINT_TIMEOUT_MS) data.fault=21U+step;
 if(!data.fault && fabsf(data.yaw)>=TEST_YAW_LIMIT_RAD) data.fault=25;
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
 if(data.imu==IMU_CAL) return (Twist){0,0,0};
 // 超时清除旧指令，保持远程模式，避免恢复开机测试。
 if(ros){
  if(now-last_velocity_ms>=VELOCITY_TIMEOUT_MS && (cmd.x || cmd.y || cmd.w)){
   cmd=(Twist){0,0,0};
   data.expired=1;
  }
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
// 只监测闭环驱动。目标轮速不受限，持续反向或疑似堵转时锁停，复位清除。
static int drive_fault(void){
 return data.fault>=1 && data.fault<=7;
}
static void check_feedback(int i){
 static unsigned reverse_ms[3],stall_ms[3];
 float ref=data.target[i];
 int driven=fabsf(ref)>=START_MIN_RPM && fabsf(data.duty[i])>=0.15f;
 if(drive_fault()) return;
 int stalled=driven && fabsf(data.rpm[i])<4.f;
 int wrong=driven && !stalled && ref*data.rpm[i]<0.f;
 reverse_ms[i]=wrong ? reverse_ms[i]+CONTROL_MS : 0;
 stall_ms[i]=stalled ? stall_ms[i]+CONTROL_MS : 0;
 if(reverse_ms[i]>=REVERSE_FAULT_MS) data.fault=i+1;
 else if(stall_ms[i]>=STALL_FAULT_MS) data.fault=i+4;
}
// 每档只写一次，主循环读取已完成档，复位后清空。
static const uint8_t levels[]=BENCH_LEVELS;
#define LEVEL_COUNT (sizeof(levels)/sizeof(levels[0]))
static BenchRow rows[LEVEL_COUNT];

BenchRow Chassis_BenchRow(unsigned index){
 BenchRow empty={0};
 if(index>=LEVEL_COUNT) return empty;
 return rows[index];
}

static float bench_step(uint32_t now,float dt){
 enum { WAITING, RUNNING, RESTING };
 static unsigned phase,elapsed_samples;
 static uint32_t since;
 static float seconds,sum[3];
 unsigned k=data.bench_rows;
 if(test_done || k>=LEVEL_COUNT){
  data.bench_done=1;
  return 0;
 }
 if(phase==WAITING){
  if(data.imu==IMU_CAL || now-start<TEST_WAIT_MS) return 0;
 }else if(phase==RESTING){
  if(now-since<BENCH_REST_MS) return 0;
 }
 if(phase!=RUNNING){
  phase=RUNNING;
  since=now;
  elapsed_samples=0;
  seconds=0;
  for(int i=0;i<3;i++) sum[i]=0;
 }
 uint32_t elapsed=now-since;
 // 当前反馈对应上一控制周期，按实测采样间隔加权。
 if(elapsed>BENCH_SKIP_MS){
  for(int i=0;i<3;i++) sum[i]+=data.rpm[i]*dt;
  seconds+=dt;
  elapsed_samples++;
 }
 if(elapsed<BENCH_RUN_MS) return levels[k]/100.f;
 BenchRow *row=&rows[k];
 row->percent=levels[k];
 row->samples=elapsed_samples;
 for(int i=0;i<3;i++) row->rpm[i]=seconds>0 ? sum[i]/seconds : 0;
 data.bench_rows=k+1;
 phase=RESTING;
 since=now;
 if(data.bench_rows==LEVEL_COUNT){
  test_done=1;
  data.bench_done=1;
 }
 return 0;
}

// 由1ms SysTick分频，串口格式化与发送不在此处执行
void Chassis_Tick(void){
 static unsigned ticks;
 if(!ready || ++ticks<CONTROL_MS) return;
 ticks=0;
 uint32_t now=HAL_GetTick();
 float dt=Encoder_Sample(data.rpm,data.count);
 uint32_t pulses=Encoder_M1Pulses();
 uint32_t edges=pulses-data.m1_pulses;
 data.m1_pulses=pulses;
 // Large unsigned counts but almost no net motion: do not increase output.
 if(fabsf(data.duty[0])>=.07f && edges>=32U &&
    fabsf((float)data.count[0])*2.f<edges && !data.fault) data.fault=7U;
 data.dt_us=(uint32_t)(dt*1000000.f+0.5f);
 data.sample_us+=data.dt_us;
 for(int i=0;i<3;i++){
  data.total[i]+=(uint32_t)data.count[i];
  check_feedback(i);
 }
 data.actual=forward(data.rpm);
 data.imu=MPU6050_ReadZ(now,&data.gyro_z);
 if(data.imu==IMU_OK) data.actual.w=data.gyro_z;
 update_pose(dt);
 // 台架测试优先于四段定位和PID，保留编码器及串口反馈。
 if(PWM_BENCH_TEST){
  float duty=bench_step(now,dt);
  for(int i=0;i<3;i++){
   data.target[i]=0; // 开环无目标转速
   data.duty[i]=Motor_Set(i,duty);
   data.ccr[i]=Motor_ReadPermille(i);
  }
  return;
 }
 // 验线时绕过 PID 和运动学，观察三路编码器的符号。
 if(wire_dir){
  // 本次测速反映上一控制周期，计入定时结束前的最后一个样本。
  for(int i=0;i<3;i++)
   data.pulse_peak[i]=fmaxf(data.pulse_peak[i],fabsf(data.rpm[i]));
  if(m1_target || (wire_pwm[0]!=0.f && !wire_pwm[1] && !wire_pwm[2])){
   float dir=m1_target ? (float)m1_target : wire_pwm[0];
   m1_quiet=fabsf(data.rpm[0])<4.f ? m1_quiet+CONTROL_MS : 0;
   if(m1_quiet>=150U || (data.rpm[0]*dir<0.f && fabsf(data.rpm[0])>4.f)) wire_dir=0;
  }
  if(now-wire_start>=wire_ms || drive_fault()) wire_dir=0;
  for(int i=0;i<3;i++){
   int track=wire_dir && i==0 && m1_target;
   data.target[i]=track ? (float)m1_target : 0.f;
   float u=PID_Step(i,data.target[i],data.rpm[i],track,track ? m1_profile : 0,dt);
   data.duty[i]=Motor_Set(i,track ? u : (wire_dir ? wire_pwm[i] : 0.f));
   data.ccr[i]=Motor_ReadPermille(i);
  }
  return;
 }
 Twist v=(WIRE_TEST_ONLY || drive_fault()) ? (Twist){0,0,0} : command(now);
 int moving=(v.x!=0.f || v.y!=0.f || v.w!=0.f);
 // 只有平移分量主导时才使用平移补偿。
 int translate=v.x*v.x+v.y*v.y > BASE_R*BASE_R*v.w*v.w;
 // 0旋转、1前后、2横移；斜向由主分量选取前馈，轮速仍按完整运动学计算。
 int profile=translate ? (fabsf(v.y)>fabsf(v.x) ? 2 : 1) : 0;
 inverse(v,data.target);
 for(int i=0;i<3;i++){
  if(!moving) data.target[i]=0.f;
  // 位置外环给出目标轮速，速度内环调节各路PWM。
  float duty=PID_Step(i,data.target[i],data.rpm[i],moving,profile,dt);
  data.duty[i]=Motor_Set(i,duty);
  data.ccr[i]=Motor_ReadPermille(i);
 }
}
