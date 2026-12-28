#include "main.h"
#include "config.h"
#include "chassis.h"
#include "motor.h"
#include "encoder.h"
#include "mpu6050.h"
#include "serial.h"
#include "pid.h"
#include <stdio.h>
#include <math.h>
UART_HandleTypeDef huart2,huart3;
TIM_HandleTypeDef htim1={.ARR=16799};
GPIO_TypeDef pb,mock_pe;
uint32_t now_ms;
uint8_t *byte_dst;
char telemetry[640];
static float simulated[3];
static uint32_t pulses;
uint32_t Encoder_M1Pulses(void){return pulses;}
uint32_t Encoder_M2Pulses(void){return 4294967291U;}
uint32_t Encoder_M2DirectionEdges(void){return 12345678U;}
static unsigned imu=IMU_OFF;
static float gyro;
void Encoder_Init(void){}
float Encoder_Sample(float rpm[3], int32_t count[3]){
 for(int i=0;i<3;i++){ rpm[i]=simulated[i]; count[i]=(int32_t)rpm[i]; }
 return .01f;
}
int Battery_PinMillivolts(void){return 1100;}
uint32_t Battery_OledBusy(void){return 3;}
#if defined(IMU_FREERTOS)
uint32_t MPU6050_GoodSamples(void){return 201;}
uint32_t MPU6050_AgeMs(void){return 2;}
uint32_t MPU6050_MaxGapMs(void){return 6;}
uint32_t ImuRTOS_Timeouts(void){return 1;}
#endif
unsigned MPU6050_ReadZ(uint32_t t,float *v){ (void)t; *v=gyro; return imu; }
unsigned MPU6050_Diag(unsigned s){return s;}
unsigned MPU6050_Recoveries(void){return 3;}
unsigned MPU6050_ProbeCount(void){return 0;}
unsigned MPU6050_Samples(void){return 200;}
unsigned MPU6050_Id(unsigned i){return i;}
unsigned MPU6050_BusError(unsigned i){return i;}
unsigned MPU6050_Attempt(void){return 0;}
float MPU6050_CalStd(void){return 0;}
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *h);
static void send_frame(const char *s){
 while(*s){*byte_dst=(uint8_t)*s++; HAL_UART_RxCpltCallback(&huart3);}
 Serial_Task();
}
static Report advance(unsigned ms){
 while(ms--){now_ms++;Chassis_Tick();}
 Serial_Task();
 return Chassis_Report();
}
static void off(Report r){
 for(int i=0;i<3;i++) assert(r.target[i]==0 && r.duty[i]==0 && r.ccr[i]==0);
}
static void stop(void){
 send_frame("V,0,0,0\n"); off(advance(10));
}
static Twist targets(Report r){
 float k=6.283185307f*WHEEL_R/60.f;
 float a=r.target[0]*k,b=r.target[1]*k,c=r.target[2]*k;
 return (Twist){(b-c)/1.73205081f,(2*a-b-c)/3.f,(a+b+c)/(3.f*BASE_R)};
}
static void test_tracking(void){
 // Feed small, nonzero rolling speeds for long tracking fixtures.
 // Complete loss of feedback is tested separately with each motor.

 imu=IMU_OK;
 for(int d=-1;d<=1;d+=2){
  const char *straight=d>0?"V,0.5,0,0\n":"V,-0.5,0,0\n";
  stop();
  simulated[0]=0;simulated[1]=10.f*d;simulated[2]=-10.f*d;
  send_frame(straight);
  assert(fabsf(targets(advance(10)).x-.2f*d)<.001f);
  // A 10 Hz planner must not restart the ramp on each update.
  for(int j=0;j<3;j++){send_frame(straight);advance(100);}
  assert(fabsf(targets(Chassis_Report()).x-.5f*d)<.001f);
  send_frame(straight);
  gyro=.3f*d;
  Twist u=targets(advance(100));
  assert(u.w*d<-.16f && u.y>0.f);
  send_frame(straight);
  gyro=0;
  u=targets(advance(100));
  assert(u.w*d<-.08f);
  imu=IMU_ERROR;
  u=targets(advance(10));
  assert(fabsf(u.w)<.001f && fabsf(u.y)<.001f);
  imu=IMU_OK;
  stop();
  simulated[0]=20.f*d;
  simulated[1]=(-10.f+17.320508f*TRACK_SIDE_SHEAR)*d;
  simulated[2]=(-10.f-17.320508f*TRACK_SIDE_SHEAR)*d;
  send_frame(d>0?"V,0,0.5,0\n":"V,0,-0.5,0\n");
  u=targets(advance(10));
  assert(u.w*d>0 && fabsf(u.x)<.00001f);
  for(int n=0;n<4;n++){
   send_frame(d>0?"V,0,0.5,0\n":"V,0,-0.5,0\n");
   u=targets(advance(100));
  }
  assert(fabsf(u.w)<.001f && fabsf(hypotf(u.x,u.y)-.5f)<.001f);
  assert(fabsf(u.x/u.y-TRACK_SIDE_SHEAR)<.001f);
  send_frame(d>0?"V,0,0.5,0\n":"V,0,-0.5,0\n");
  gyro=d*.55f;
  u=targets(advance(100));
  assert(u.w*d<0);
  send_frame(d>0?"V,.3,0,.2\n":"V,.3,0,-.2\n");
  u=targets(advance(50));
  assert(u.w*d>=.119f && u.w*d<.20f && fabsf(u.y)<.001f);
  send_frame("V,0,0,-1.6\n");
  assert(fabsf(targets(advance(50)).w+1.6f)<.001f);
  stop();
  gyro=0;
 }
 simulated[0]=0;simulated[1]=10;simulated[2]=-10;
 // Same-direction packet gaps must not redefine the initial heading.
 // All zero ticks, including those with rotation, must remain unpowered.
 for(int hold=30;hold<=630;hold+=300){
  send_frame("V,0.5,0,0\n");
  for(int n=0;n<3;n++){send_frame("V,0.5,0,0\n");advance(100);}
  send_frame("V,0.5,0,0\n");
  gyro=.4f;
  advance(100);
  send_frame("V,0,0,0\n");
  for(int n=0;n<hold;n+=10) off(advance(10));
  gyro=0;
  send_frame("V,0.5,0,0\n");
  Twist resumed=targets(advance(10));
  if(hold<550) assert(resumed.w<-.1f);
  else assert(fabsf(resumed.w)<.001f);
  if(hold==30) assert(resumed.x>.49f);
  else assert(resumed.x<=.201f);
  stop();
  send_frame("V,-0.5,0,0\n");
  assert(fabsf(targets(advance(10)).w)<.001f);
  stop();
 }
 memset(simulated,0,sizeof simulated);
 // Moving input with zero command must not trigger yaw correction.
 // Sample two distinct 10 ms readings between UART updates.
 advance(50-now_ms%50+10);
 Chassis_OdomReport();
 gyro=.6f;off(advance(10));
 gyro=0;off(advance(10));
 assert(fabsf(Chassis_OdomReport().actual.w-.3f)<.001f);
 assert(Chassis_Report().actual.w==0);
 for(int sign=-1;sign<=1;sign+=2){
  float duty=0;
  for(int j=0;j<50;j++)
   duty=PID_Step(0,14.f*sign,0,1,M1_LINE_TRIM,.01f);
  assert(duty*sign>0 && fabsf(duty)<=.0841f);
  assert(PID_Step(0,0,0,0,1,.01f)==0);
 }
 imu=IMU_OFF;
 puts("PASS body tracking, planner arcs, IMU fallback, zero drive, odometry averaging");
}
// Replay sanitized telemetry only. The executable uses the host HAL stubs.
static int replay_tracking(void){
 unsigned frames=0;
 Twist v;
 imu=IMU_OK;
 while(scanf("%f%f%f%f%f%f%f",&v.x,&v.y,&v.w,&gyro,
             &simulated[0],&simulated[1],&simulated[2])==7){
  assert(Chassis_Command(v));
  Report r=advance(10);
  if(r.fault){
   off(r);
   fprintf(stderr,"feedback fault %u at tick %u, outputs off\n",r.fault,frames+1);
   return 2;
  }
  if(!v.x && !v.y && !v.w) off(r);
  Twist u=targets(r);
  for(int i=0;i<3;i++) assert(isfinite(r.duty[i]) && fabsf(r.duty[i])<=1.f);
  printf("%.5f,%.5f,%.5f,%.5f,%.5f,%.5f\n",u.x,u.y,u.w,r.duty[0],r.duty[1],r.duty[2]);
  frames++;
 }
 return frames ? 0 : 1;
}
static void test_response(void){
 // On a pure rotation all targets are equal. Move the leading wheel
 // between all three positions and verify the others retain their PID.
 for(int lead=0;lead<3;lead++) for(int d=-1;d<=1;d+=2){
  imu=IMU_OFF;gyro=0;
  memset(simulated,0,sizeof simulated);
  stop();off(advance(600));
  Report r[40];
  for(int t=0;t<40;t++){
   if(t%5==0) send_frame(d>0?"V,0,0,1.6\n":"V,0,0,-1.6\n");
   for(int i=0;i<3;i++) simulated[i]=t?d*(i==lead && t<22?45.f:10.f):0.f;
   r[t]=advance(10);
  }
  stop();
  for(int i=0;i<3;i++){
   int cuts=0;
   for(int t=0;t<40;t++){
    float base=fabsf(PID_Step(i,r[t].target[i],r[t].rpm[i],1,0,.01f));
    float actual=fabsf(r[t].duty[i]);
    assert(actual>=.82f*base-1e-5f && actual<=base+1e-5f);
    if(actual<base-1e-5f){
     assert(i==lead && t>=4 && t<22);
     cuts++;
    }
   }
   assert((cuts>0)==(i==lead));
   PID_Step(i,0,0,0,0,.01f);
  }
 }
 memset(simulated,0,sizeof simulated);stop();
 puts("PASS three-wheel encoder balance, both signs, recovery and reset");
}
static int test_missing(int missing){
 imu=IMU_OK;
 for(int i=0;i<3;i++) simulated[i]=i==missing?0.f:70.f;
 for(int t=0;t<70 && !Chassis_Report().fault;t++){
  if(t%5==0) send_frame("V,0,0,1.6\n");
  advance(10);
 }
 Report r=Chassis_Report();
 assert(r.fault==4u+(unsigned)missing);off(r);
 stop();off(advance(100));
 assert(!Chassis_Command((Twist){.5f,0,0}));
 assert(!Chassis_M1Test(250,0));
 off(advance(300));
 char code[16];snprintf(code,sizeof code,",fault=%u,",r.fault);
 assert(strstr(telemetry,code));
 printf("PASS M%d missing feedback latched, zero cannot restart\n",missing+1);
 return 0;
}
static void test_side_launch(void){
 const char *frames[]={"V,0,0.25,0\n","V,0,-0.25,0\n","V,0,0.5,0\n","V,0,-0.5,0\n"};
 for(unsigned n=0;n<4;n++){
  stop();
  send_frame(frames[n]);
  Report r=advance(10);
  float normal[3];
  for(int i=0;i<3;i++){
   PID_Step(i,0,0,0,2,.01f);
   normal[i]=fabsf(PID_Step(i,r.target[i],0,1,2,.01f));
   float u=fabsf(r.duty[i]);
   assert(r.target[i]*r.duty[i]>0.f);
   assert(i==1 ? u>normal[i] : u<normal[i]);
   printf(" %+.1fRPM %.2f->%.2f%%",r.target[i],100.f*normal[i],100.f*u);
  }
  puts("");
  // M1 behind both followers. At the same feedback the balance trim must disappear.
  stop();
  simulated[1]=r.target[1]*.25f; simulated[2]=r.target[2]*.25f;
  send_frame(frames[n]);r=advance(10);
  for(int i=0;i<3;i++){
   PID_Step(i,0,0,0,2,.01f);
   assert(fabsf(PID_Step(i,r.target[i],simulated[i],1,2,.01f)-r.duty[i])<1e-6f);
   simulated[i]=0;
  }
 }
 stop();
 // The side trim fades without restarting on repeated commands.
 for(int i=0;i<3;i++){
  float u[30];
  for(int k=0;k<30;k++) u[k]=PID_StepBalanced(i,60,25,1,2,.01f,1.f);
  PID_Step(i,0,0,0,2,.01f);
  for(int k=0;k<30;k++){
   float diff=fabsf(u[k]-PID_Step(i,60,25,1,2,.01f));
   if(k==0) assert(diff>1e-5f);
   if(k>=22) assert(diff<1e-6f);
  }
 }
 stop();
}
static void test_side_taps(void){
 for(int d=-1;d<=1;d+=2){
  const char *frame=d>0?"V,0,0.5,0\n":"V,0,-0.5,0\n";
  imu=IMU_OK;
  gyro=.3f*d;
  // A stale heading and a short zero gap must not split rear targets.
  for(int click=0;click<3;click++){
   send_frame(frame);
   for(int tick=0;tick<11;tick++){
    Report r=advance(10);
    assert(fabsf(r.target[1]-r.target[2])<.0001f);
    assert(r.target[1]*d<0 && r.target[0]*d>0);
   }
   assert(targets(Chassis_Report()).w*d<0);
   stop();
   off(advance(click==0?20:200));
  }
  gyro=0;
  imu=IMU_OFF;
  stop();
  // Repeated V packets extend a hold without restarting the launch.
  simulated[0]=20.f*d;simulated[1]=simulated[2]=-10.f*d;
  float ratio=0;
  for(int j=0;j<40;j++){
   if(j%8==0) send_frame(frame);
   Twist u=targets(advance(10));
   float next=u.x/u.y;
   if(j<20) assert(fabsf(next)<1e-6f);
   assert(next>=ratio-1e-6f && next-ratio<.009f);
   ratio=next;
  }
  assert(fabsf(ratio-TRACK_SIDE_SHEAR)<1e-5f);
  stop();
  memset(simulated,0,sizeof simulated);
  // Compare two runs with identical feedback on the leading wheel.
  // Once the other side falls behind, only the leader should lose drive.
  for(int leader=1;leader<=2;leader++){
   float normal[2][10];
   float progress=0.f,prev=0.f;
   for(int scenario=0;scenario<3;scenario++){
    send_frame(frame);
    for(int j=0;j<10;j++){
     // Both followers are ahead of stationary M1 by >15%, keeping
     // the existing three-wheel Kp adjustment off in all three runs.
     for(int i=1;i<=2;i++)
      simulated[i]=j==0?0.f:-d*(scenario==0 || (scenario==1 && i==leader)?28.f:13.f);
     Report r=advance(10);
     assert(fabsf(r.target[1]-r.target[2])<.0001f);
     if(scenario==0){
      if(j) progress+=(.01f/.045f)*(fminf(1.2f,28.f/prev)-progress);
      prev=fabsf(r.target[leader]);
      // Both followers also lead M1. Recover the unscaled duty so the
      // larger of the two corrections can be checked without stacking.
      float sync=j<4?0.f:fminf(.18f,.55f*fmaxf(0.f,progress-.08f));
      normal[0][j]=fabsf(r.duty[leader])/(1.f-sync);
      normal[1][j]=sync;
     }
     if(scenario==1){
      float sync=normal[1][j];
      normal[1][j]=fabsf(r.duty[3-leader]);
      // 15 RPM gap = 0.9 degrees per tick. Ignore the first degree.
      float gap=fmaxf(0.f,.9f*j-1.f);
      float scale=1.f-fmaxf(sync,fminf(.20f,.04f*gap));
      assert(fabsf(fabsf(r.duty[leader])-normal[0][j]*scale)<1e-6f);
     }
     if(scenario==2) assert(fabsf(fabsf(r.duty[3-leader])-normal[1][j])<1e-6f);
    }
    memset(simulated,0,sizeof simulated);
    stop();
   }
  }
 }
 puts("PASS A/D taps, equal targets, leader-only feedback, steering ramp");
}
static void test_motion_feedback(void){
 // End-to-end serial -> inverse kinematics -> speed feedback -> timer.
 // Cover both signs on all axes, all four diagonals and wheel isolation.
 static const char *frames[]={
  "V,0.18,0,0\n","V,-0.18,0,0\n","V,0,0.18,0\n","V,0,-0.18,0\n",
  "V,0.134,0.134,0\n","V,-0.134,-0.134,0\n",
  "V,0.134,-0.134,0\n","V,-0.134,0.134,0\n",
  "V,0,0,0.65\n","V,0,0,-0.65\n",
  "V,0,0.031,0.120\n","V,0.027,-0.016,0.120\n","V,-0.027,-0.016,0.120\n"
 };
 for(unsigned n=0;n<sizeof frames/sizeof frames[0];n++){
  send_frame(frames[n]);
  Report initial=advance(10);
  int active=0;
  for(int i=0;i<3;i++){
   float target=initial.target[i];
   if(fabsf(target)<.5f){
    assert(!initial.ccr[i]);
    continue;
   }
   if(n>=10) assert((unsigned)i==n-10);
   assert(initial.ccr[i]*target>0);
   active++;
   simulated[i]=target;
  }
  assert(active==(n<2?2:n<10?3:1));
  Report steady=advance(100);
  for(int i=0;i<3;i++) simulated[i]*=4;
  Report fast=advance(100);
  for(int i=0;i<3;i++){
   if(simulated[i]) assert(fabsf(fast.duty[i])<fabsf(steady.duty[i]));
   else assert(!steady.ccr[i] && !fast.ccr[i]);
   simulated[i]=0;
  }
  stop();
 }
}
static void test_m2_assist(void){
 // The extra margin belongs only to the loaded reverse start. Each
 // condition below must cancel it on that very tick.
 const float cut[]={0.f,1.6f,-.8f,-9.f,-16.f,-30.f};
 for(unsigned n=0;n<sizeof cut/sizeof cut[0];n++){
  PID_Step(1,0,0,0,1,.01f);
  float u=0;
  for(int j=0;j<9;j++){
   u=-PID_Step(1,-16,-5,1,1,.01f);
   assert(u>0 && u<=M2_REV_ASSIST_CAP);
   if(j<2) assert(u<=M2_START_CAP);
  }
  assert(u>.175f);
  assert(-PID_Step(1,-16,cut[n],1,1,.01f)<=M2_START_CAP);
 }
 PID_Step(1,0,0,0,1,.01f);
 for(int k=0;k<65;k++){
  float u=-PID_Step(1,-16,-5,1,1,.01f);
  if(k>=14) assert(u<=M2_START_CAP);
 }
 for(int sign=-1;sign<=1;sign+=2){
  PID_Step(1,0,0,0,1,.01f);
  for(int k=0;k<35;k++){
   float rpm=sign>0 ? 5.f : (k%2 ? -7.f : 0.f);
   assert(fabsf(PID_Step(1,16*sign,rpm,1,1,.01f))<=M2_START_CAP);
  }
 }
 assert(PID_Step(1,0,0,0,1,.01f)==0.f);
}
static void test_ros_feed(void){
 // A small ROS correction crosses the diagonal without selecting side
 // feedforward. A true change to side travel must still select it.
 send_frame("V,-0.134,-0.134,0\n");
 Report diagonal=advance(10);
 send_frame("V,-0.134,-0.135,0\n");
 Report corrected=advance(10);
 assert(corrected.target[1]>diagonal.target[1]);
 assert(fabsf(corrected.duty[1]-diagonal.duty[1])<.001f);
 stop();
 send_frame("V,-0.134,-0.135,0\n");
 Report side=advance(10);
 assert(fabsf(side.target[1]-corrected.target[1])<.001f);
 assert(fabsf(side.duty[1])<fabsf(corrected.duty[1])-.04f);
 stop();
 // A 10 Hz planner ramps through small targets before applying useful drive.
 const float ramp[]={2,4,7,9};
 PID_Step(1,0,0,0,1,.01f);
 for(unsigned j=0;j<sizeof ramp/sizeof ramp[0];j++)
  for(int k=0;k<10;k++) PID_Step(1,-ramp[j],0,1,1,.01f);
 float u=-PID_Step(1,-16,0,1,1,.01f);
 assert(u>.16f && u<=M2_START_CAP);
 for(int n=0;n<30;n++) u=-PID_Step(1,-16,0,1,1,.01f);
 assert(u<.11f);
 // Repeated nonzero changes must not trigger a new launch.
 for(int k=0;k<15;k++) PID_Step(1,-7,0,1,1,.01f);
 assert(-PID_Step(1,-16,0,1,1,.01f)<.11f);
 for(unsigned k=0;k<6;k++) for(int profile=1;profile<=2;profile++){
  if(profile==2 && k!=3 && k!=4) continue;
  int first=profile==2 || k==2 ? 10:24;
  int last=profile==2 ? 48:75;
  float sign=k%2?-1.f:1.f;
  for(int rolling=0;rolling<2;rolling++){
   float previous=0;
   for(int r=first;r<=last;r++){
    PID_Step(k/2,0,0,0,profile,.01f);
    float val=sign*PID_Step(k/2,r*sign,rolling?r*sign:0,1,profile,.01f);
    assert(val>0 && val<=.25f && val>=previous-.00001f);
    previous=val;
   }
  }
  PID_Step(k/2,0,0,0,profile,.01f);
 }
 // Small speed errors do not accumulate during a long constant command.
 float base=PID_Step(0,43,42,1,1,.01f);
 for(int k=0;k<200;k++)
  assert(fabsf(PID_Step(0,43,42,1,1,.01f)-base)<1.e-5f);
 PID_Step(0,0,0,0,1,.01f);
}
static void test_loops(void){
 test_ros_feed();
 test_m2_assist();
 // The Z log showed 16.8 RPM in one tick with a 14.8 RPM interval mean.
 // Do not lose the entire rolling term in one tick on crossing 15 RPM.
 PID_Step(1,0,0,0,1,.01f);
 for(int k=0;k<10;k++) PID_Step(1,-16.3f,-7.7f,1,1,.01f);
 for(int k=0;k<4;k++) PID_Step(1,-15.f,-14.3f,1,1,.01f);
 float crossing=-PID_Step(1,-15.f,-16.8f,1,1,.01f);
 assert(crossing>.12f && crossing<.16f);
 assert(-PID_Step(1,-15.f,-16.8f,1,1,.01f)<.10f);
 for(int k=0;k<10;k++) PID_Step(1,-15.f,-8.f,1,1,.01f);
 assert(-PID_Step(1,-15.f,-20.f,1,1,.01f)<.10f);
 for(int k=0;k<20;k++) PID_Step(1,-15.f,0.f,1,1,.01f);
 assert(-PID_Step(1,-15.f,-15.f,1,1,.01f)<.10f);
 // V9: sustained slow progress below 4 RPM should engage load support.
 // Zero feedback, isolated counts and reversal cannot keep it engaged.
 PID_Step(1,0,0,0,1,.01f);
 float support=0;
 for(int k=0;k<40;k++) support=-PID_Step(1,-16,-2.4f,1,1,.01f);
 assert(support>.15f && support<=M2_START_CAP);
 for(int k=0;k<20;k++) support=-PID_Step(1,-16,0,1,1,.01f);
 assert(support<.12f);
 for(int k=0;k<30;k++)
  assert(-PID_Step(1,-16,k%5==0?-.80f:0.f,1,1,.01f)<.12f);
 for(int k=0;k<20;k++) PID_Step(1,-16,-2.4f,1,1,.01f);
 assert(-PID_Step(1,-16,6.f,1,1,.01f)<.13f);
 // Loaded M2 follower: no 20% launch pulse, no windup at zero feedback.
 PID_Step(1,0,0,0,1,.01f);
 float low=fabsf(PID_Step(1,-16,0,1,1,.01f));
 assert(low>.155f && low<=M2_START_CAP);
 for(int k=0;k<50;k++){
  float next=-PID_Step(1,-16,0,1,1,.01f);
  assert(next<=low+1e-6f && next>.09f);
  low=next;
 }
 for(int i=0;i<=1;i++) for(int dir=-1;dir<=1;dir+=2){
  int profile=i==0?2:1;
  PID_Step(i,0,0,0,profile,.01f);
  float duty=0;
  for(int k=0;k<40;k++){
   // Three 10ms ticks of seemingly good feedback, then no net motion.
   float sample=k>0 && k<=3 ? 16.f*dir : 0.f;
   duty=dir*PID_Step(i,16.f*dir,sample,1,profile,.01f);
   assert(duty>0 && duty<=(i==0?M1_START_CAP:M2_START_CAP));
   if(k==9) assert(duty>(i==0?.18f:.15f));
   if(k==30) assert(duty<.101f);
  }
  assert(PID_Step(i,0,0,0,profile,.01f)==0);
  assert(dir*PID_Step(i,dir*16,0,1,profile,.01f)>.10f);
  assert(PID_Step(i,0,0,0,profile,.01f)==0);
 }
 for(int k=0;k<30;k++)
  assert(fabsf(PID_Step(1,-16,-8,1,1,.01f))<=M2_START_CAP);
 for(int k=0;k<35;k++)
  assert(fabsf(PID_Step(1,-16,0,1,1,.01f))<=M2_START_CAP);
 PID_Step(1,0,0,0,1,.01f);
 for(int k=0;k<5;k++) PID_Step(1,-16,-11,1,1,.01f);
 for(int k=0;k<6;k++) {
  float u=-PID_Step(1,-16,1.6f,1,1,.01f);
  assert(u>.15f && u<=M2_START_CAP);
 }
 assert(-PID_Step(1,-16,6.f,1,1,.01f)<.13f);
 for(int k=0;k<15;k++) PID_Step(1,-16,0,1,1,.01f);
 assert(-PID_Step(1,-16,0,1,1,.01f)<.101f);
 PID_Step(1,0,0,0,1,.01f);
 float normal=-PID_Step(1,-16,-16,1,1,.01f);
 assert(fabsf(PID_Step(1,-16,-23,1,1,.01f)+normal)<1e-5f);
 float fast=0;
 for(int k=0;k<5;k++) fast=-PID_Step(1,-16,-23,1,1,.01f);
 assert(fast>=0.f && fast<.8f*normal);
 PID_Step(1,0,0,0,1,.01f);
 float launch=-PID_Step(1,-60,0,1,1,.01f);
 float roll=0;
 for(int k=0;k<20;k++) roll=-PID_Step(1,-60,-60,1,1,.01f);
 assert(launch>.18f && roll>.11f && roll<.14f);
 for(int k=0;k<10;k++) assert(-PID_Step(1,-60,0,1,1,.01f)<launch);
 assert(PID_Step(1,0,0,0,1,.01f)==0);
 assert(fabsf(PID_Step(1,-60,0,1,1,.01f)+launch)<1e-6f);
 for(int dir=-1;dir<=1;dir+=2){
  PID_Step(1,0,0,0,1,.01f);
  float lag=0.f;
  for(int k=0;k<35;k++) PID_Step(1,16*dir,16*dir,1,1,.01f);
  for(int k=0;k<6;k++) lag=PID_Step(1,16*dir,7*dir,1,1,.01f)*dir;
  assert(lag>.13f && lag<=M2_START_CAP);
  if(dir<0) assert(lag>=M2_START_FF);
  for(int k=0;k<15;k++) lag=PID_Step(1,16*dir,0,1,1,.01f)*dir;
  assert(lag<.105f);
  for(int k=0;k<6;k++) lag=PID_Step(1,16*dir,70*dir,1,1,.01f)*dir;
  assert(lag==0.f);
  PID_Step(1,0,0,0,1,.01f);
  float steady=PID_Step(1,60*dir,60*dir,1,1,.01f)*dir;
  float spike=PID_Step(1,60*dir,129*dir,1,1,.01f)*dir;
  assert(fabsf(steady-spike)<1e-5f);
  assert(PID_Step(1,60*dir,125*dir,1,1,.01f)==0.f);
  assert(PID_Step(1,0,125*dir,0,1,.01f)==0.f);
  assert(fabsf(PID_Step(1,60*dir,60*dir,1,1,.01f)*dir-steady)<1e-5f);
 }
 for(unsigned i=0;i<3;i++) for(int sign=-1;sign<=1;sign+=2)
 for(int mode=0;mode<3;mode++){
  PID_Step(i,0,0,0,mode,.01f);
  for(int k=0;k<20;k++) PID_Step(i,100*sign,60*sign,1,mode,.01f);
  float down=PID_Step(i,60*sign,60*sign,1,mode,.01f);
  assert(PID_Step(i,0,60*sign,1,mode,.01f)==0.f);
  float fresh=PID_Step(i,60*sign,60*sign,1,mode,.01f);
  assert(fabsf(down-fresh)<1e-6f);
  float u=0;
  PID_Step(i,0,0,0,mode,.01f);
  for(int k=0;k<500;k++){
   u=PID_Step(i,1150*sign,650*sign,1,mode,.01f);
   assert(u*sign>0 && u*sign<=1);
  }
  assert(u*sign>0.99999f);
  assert(PID_Step(i,50*sign,650*sign,1,mode,.01f)==0);
  assert(PID_Step(i,0,0,0,mode,.01f)==0);
  assert(PID_Step(i,400*sign,300*sign,1,mode,.01f)*sign>0);
  assert(PID_Step(i,NAN,0,1,mode,.01f)==0);
  assert(Motor_Set(i,1.2f*sign)==sign && Motor_ReadPermille(i)==sign*1000);
  const unsigned dir_pin[]={GPIO_PIN_14,GPIO_PIN_15,GPIO_PIN_8};
  assert(htim1.CCR[i]==16800 && htim1.CCR[3]==0);
  assert(!!(pb.IDR & dir_pin[i])==(sign<0) && !(pb.IDR & GPIO_PIN_9));
  assert(Motor_Set(i,-sign)==0 && Motor_ReadPermille(i)==0);
  assert(Motor_Set(i,-sign)==-sign && Motor_ReadPermille(i)==-sign*1000);
  assert(Motor_Set(i,NAN)==0);
 }
}
// Deterministic host-only perturbation. The test motor model is not a
// calibration of the actual load. No hardware or serial port is opened.
static int sweep(void){
 const float pi=3.14159265f;
 const float speeds[]={.05f,.10f,.15f,.20f,.24f,.30f,.40f,.50f,.65f,.80f,1.f,1.2f};
 const float tau[3]={.07f,.12f,.09f},drive[3]={1480.f,1300.f,1580.f};
 imu=IMU_OK;
 puts("speed_mps,angle_deg,x_m,y_m,along_m,cross_cm,yaw_deg,peak_pwm,watchdog_ms");
 for(unsigned i=0;i<sizeof speeds/sizeof speeds[0];i++){
  uint32_t seed=20261224U;
  for(int deg=0;deg<=360;){
   int gap=1+(int)((seed=1664525U*seed+1013904223U)>>16)%5;
   if(deg%45+gap>45) gap=45-deg%45;
   float a=deg*pi/180.f,c=cosf(a),s=sinf(a);
   float h=0,x=0,y=0,peak=0;
   char frame[64];
   snprintf(frame,sizeof frame,"V,%.5f,%.5f,0\n",-speeds[i]*c,-speeds[i]*s);
   gyro=0;
   memset(simulated,0,sizeof simulated);
   stop();off(advance(600));
   for(int j=0;j<120;j++){
    if(j%10==0)send_frame(frame);
    Report r=advance(10);
    for(int m=0;m<3;m++){
     float u=r.duty[m];
     assert(isfinite(u) && fabsf(u)<=1.f);
     peak=fmaxf(peak,fabsf(u));
     float demand=copysignf(fmaxf(0.f,fabsf(u)-.065f)*drive[m],u);
     simulated[m]+=(demand-simulated[m])*.01f/tau[m];
    }
    float k=6.283185307f*WHEEL_R/60.f;
    float vx=(simulated[2]-simulated[1])*k/1.73205081f;
    float vy=(simulated[1]+simulated[2]-2*simulated[0])*k/3.f;
    // Independent shear and a short yaw disturbance, both synthetic.
    vx-=.09f*vy;
    gyro=(simulated[0]+simulated[1]+simulated[2])*k/(3.f*BASE_R);
    if(j>=25 && j<40)gyro+=.12f;
    h-=gyro*.01f;
    x+=.01f*(cosf(h)*vx-sinf(h)*vy);
    y+=.01f*(sinf(h)*vx+cosf(h)*vy);
   }
   // Last frame was at t=1100 ms. Exercise total loss of commands.
   assert(!Chassis_Expired());
   advance(90);assert(!Chassis_Expired());
   off(advance(10));assert(Chassis_Expired());
   send_frame(frame);off(advance(10));assert(Chassis_Expired());
   assert(isfinite(x) && isfinite(y) && isfinite(h));
   printf("%.2f,%d,%.5f,%.5f,%.5f,%.3f,%.3f,%.4f,%u\n",
          speeds[i],deg,x,y,x*c+y*s,100.f*(y*c-x*s),h*180.f/pi,peak,CMD_TIMEOUT_MS);
   deg+=gap;
  }
 }
 return 0;
}
static void test_coast(void){
 imu=IMU_OK;gyro=0;
 for(int d=-1;d<=1;d+=2){
  const char *fast=d>0?"V,0,0,2\n":"V,0,0,-2\n";
  const char *slow=d>0?"V,0,0,1.5\n":"V,0,0,-1.5\n";
  for(int i=0;i<3;i++) simulated[i]=82.f*d;
  send_frame(fast);
  Report r=advance(60);
  for(int i=0;i<3;i++) assert(r.duty[i]*d>0);
  send_frame(slow);r=advance(10);
  for(int i=0;i<3;i++) assert(r.target[i]*d>60 && !r.ccr[i]);
  simulated[0]=65.f*d;r=advance(10);
  assert(r.duty[0]*d>0 && !r.ccr[1] && !r.ccr[2]);
  stop();off(advance(60));
  assert(Chassis_Report().rolling==7);
  simulated[0]=simulated[2]=0;
  off(advance(40));assert(Chassis_Report().rolling==7);
  off(advance(10));assert(Chassis_Report().rolling==2);
  simulated[1]=0;off(advance(50));assert(!Chassis_Report().rolling);
  simulated[1]=-9*d;off(advance(10));assert(Chassis_Report().rolling==2);
  simulated[1]=0;
  // A short stop retains the measured lateral drift; no drive until a
  // new command, and the correction must point back toward the line.
  stop();off(advance(600));
  send_frame("V,0.5,0,0\n");advance(60);
  stop();
  simulated[0]=40.f*d;
  off(advance(120));
  simulated[0]=0;
  send_frame("V,0.5,0,0\n");
  assert(targets(advance(10)).y*d<-.005f);
  stop();off(advance(600));
  send_frame("V,0.5,0,0\n");
  assert(fabsf(targets(advance(10)).y)<.0001f);
  stop();off(advance(IMU_QUIET_MS));
 }
 puts("PASS encoder deceleration, zero PWM, independent settling and drift correction");
}
static void test_stop_feedback(void){
 imu=IMU_OK;
 assert(Chassis_StillForIMU());
 for(int d=-1;d<=1;d+=2){
  simulated[1]=120.f*d;simulated[2]=-120.f*d;
  const char *go=d>0?"V,0.5,0,0\n":"V,-0.5,0,0\n";
  for(int k=0;k<3;k++){send_frame(go);advance(100);}
  assert(!Chassis_StillForIMU());
  stop();
  Report r=advance(150);
  off(r);assert(!r.stop_demand[1]);
  gyro=.25f*d;
  r=advance(10);
  off(r);assert(!r.stop_demand[0] && d*r.stop_demand[1]<0 && d*r.stop_demand[2]>0);
  assert(abs(r.stop_demand[1])>abs(r.stop_demand[2]));
  simulated[1]=-20.f*d;
  r=advance(10);off(r);assert(!r.stop_demand[1]);
  simulated[1]=120.f*d;gyro=0;
  r=advance(10);off(r);assert(!r.stop_demand[1]);
  imu=IMU_ERROR;r=advance(10);off(r);assert(!r.stop_demand[2]);
  imu=IMU_OK;r=advance(10);off(r);assert(!r.stop_demand[2]);
  memset(simulated,0,sizeof simulated);
  off(advance(IMU_QUIET_MS-10));assert(!Chassis_StillForIMU());
  off(advance(10));assert(Chassis_StillForIMU());
  simulated[0]=4.f;
  off(advance(10));assert(!Chassis_StillForIMU());
  simulated[0]=0;off(advance(IMU_QUIET_MS));
  assert(Chassis_StillForIMU());
 }
 assert(strstr(telemetry,",ir=3,bs=0/0/0\n"));
 puts("PASS stationary qualification, IMU damping monitor and zero output");
}
// Same controller and ramp, with and without forward launch handling.
// These first-order plants are regression fixtures, not measured motors.
static void forward_launch(void){
 const float drive[]={3200,3200,2600,1300,1000};
 const float tau[]={.04f,.04f,.08f,.12f,.10f};
 const float friction[]={.014f,.014f,.015f,.10f,.15f};
 for(int i=1;i<=2;i++) for(int j=0;j<5;j++){
  float peak[2]={0},error[2]={0},start[2]={0};
  float sign=i==1?-1.f:1.f;
  for(int mode=0;mode<2;mode++){
   float v=0,prev=0;
   assert(!PID_Step(i,0,0,0,1,.01f));
   for(int n=0;n<200;n++){
    float target=fminf(148.f,59.f+4.45f*n);
    float u=sign*PID_Step(i,sign*target,sign*v,1,mode?FORWARD_RUN:1,.01f);
    assert(u>=0 && u<=1);
    v+=(drive[j]*fmaxf(0,(j?prev:u)-friction[j])-v)*.01f/tau[j];
    prev=u;
    peak[mode]=fmaxf(peak[mode],v);
    if(n<20) start[mode]+=v;
    if(n>=20 && n<80) error[mode]+=fabsf(v-148.f)/60.f;
   }
   assert(fabsf(v-148.f)<1.f);
   assert(!PID_Step(i,0,sign*v,0,FORWARD_RUN,.01f));
  }
  if(j<3){
   assert(peak[1]<175 && peak[1]<peak[0]);
   assert(error[1]<6 && error[1]<error[0]);
  }else{
   assert(start[1]>.85f*start[0] && peak[1]<peak[0]+2.f);
  }
  printf("M%d model %d peak %.1f -> %.1f RPM, MAE %.1f -> %.1f\n",
         i+1,j,peak[0],peak[1],error[0],error[1]);
  // One zero command while coasting at the setpoint, then resume W.
  float v=148.f,prev=0.f,lo=v,hi=v,mae=0.f;
  assert(!PID_Step(i,0,sign*v,0,FORWARD_RUN,.01f));
  for(int n=0;n<80;n++){
   float u=sign*PID_Step(i,sign*148.f,sign*v,1,FORWARD_RUN,.01f);
   assert(u>=0.f && u<=1.f);
   v+=(drive[j]*fmaxf(0.f,(j?prev:u)-friction[j])-v)*.01f/tau[j];
   prev=u;
   lo=fminf(lo,v);
   hi=fmaxf(hi,v);
   mae+=fabsf(v-148.f)/80.f;
  }
  printf("M%d rolling restart %d range %.1f..%.1f MAE %.1f\n",i+1,j,lo,hi,mae);
  assert(hi<170.f);
  if(j<3) assert(lo>105.f && mae<6.f);
  if(j==3) assert(lo>65.f && mae<22.f);
  if(j==4) assert(lo>43.f && mae<38.f);
  assert(!PID_Step(i,0,sign*v,0,FORWARD_RUN,.01f));
 }
}

int main(int argc,char **argv){
 if(argc==1) forward_launch();
 Chassis_Init(); Serial_Init();
 off(advance(2400));
 assert(Chassis_StillForIMU());
 if(argc==2 && !strcmp(argv[1],"m1spike")){
  imu=IMU_OK; gyro=0;
  send_frame("V,-0.6,0,0\n");
  simulated[1]=-49.7f;simulated[2]=69.f;
  simulated[0]=3872.5f;
  Report spike=advance(10);
  off(spike);
  assert(spike.m1_rejected==1 && spike.rpm[0]==3872.5f);
  assert(fabsf(spike.actual.y)<.06f && fabsf(spike.actual.x)<.21f);
  simulated[0]=-19.3f;
  assert(advance(10).m1_rejected==1 && !Chassis_Expired());
  simulated[0]=-3227.6f;
  off(advance(30));
  assert(Chassis_Expired() && Chassis_Report().m1_rejected==4);
  assert(!Chassis_Command((Twist){.5f,0,0}));
  simulated[0]=simulated[1]=simulated[2]=0;
  stop();off(advance(100));
  assert(!Chassis_Expired() && strstr(telemetry,",m1rej=4,"));
  assert(Chassis_Command((Twist){.5f,0,0}));
  puts("PASS M1 spikes, zero output and odometry isolation");return 0;
 }
 if(argc==2 && !strncmp(argv[1],"missing",7) && argv[1][7]>='1' && argv[1][7]<='3') return test_missing(argv[1][7]-'1');
 if(argc==2 && !strcmp(argv[1],"brake")){test_coast();test_stop_feedback();return 0;}
 if(argc==2 && !strcmp(argv[1],"replay")) return replay_tracking();
 if(argc==2 && !strcmp(argv[1],"sweep")) return sweep();
 if(argc>1 && (!strcmp(argv[1],"m2stall") || !strcmp(argv[1],"m2positive") ||
                !strcmp(argv[1],"m1low"))){
  int m1=!strcmp(argv[1],"m1low");
  int dir=!strcmp(argv[1],"m2stall") ? -1 : 1;
  int i=m1?0:1;
  send_frame(m1?"V,0,0.031,0.120\n":dir>0?"V,0.027,-0.016,0.120\n":"V,-0.127,-0.127,0\n");
  if(dir<0){simulated[0]=-43;simulated[2]=59;}
  Report f;
  for(int n=0;n<3;n++){
   send_frame(m1?"V,0,0.031,0.120\n":dir>0?"V,0.027,-0.016,0.120\n":"V,-0.127,-0.127,0\n");
   f=advance(100);
  }
  assert(dir*f.target[i]>15 && dir*f.target[i]<17);
  assert(fabsf(f.duty[i])<=(i==0?M1_START_CAP:M2_START_CAP));
  off(advance(100));assert(Chassis_Expired());stop();
  printf("PASS %s low duty timeout\n",argv[1]);return 0;
 }
 if(argc>1){
  int reverse=!strcmp(argv[1],"reverse");
  send_frame("V,0,1,0\n");
  simulated[0]=reverse?-50:0;
  simulated[1]=simulated[2]=-40;
  assert(advance(190).ccr[0]>0);
  off(advance(10));assert(Chassis_Expired());
  send_frame("V,0,2,0\n");
  off(advance(10));stop();
  printf("PASS %s timeout and stale restart rejected\n",argv[1]);return 0;
 }
 test_response();
 test_side_launch();
 test_side_taps();
 test_tracking();
 test_motion_feedback();
 test_loops();
 imu=IMU_CAL;send_frame("V,0,1,0\n");assert(advance(10).target[0]>0);
 imu=IMU_OFF;stop();
 send_frame("V,1.20,-0.80,5.00\r\n");
 Report r=advance(50);
 float k=60.f/(6.283185307f*WHEEL_R);
 assert(fabsf(r.target[0]-k*(-.8f+.13f*5))<.01f);
 assert(fabsf(r.target[1]-k*(.8660254f*1.2f+.4f+.65f))<.01f);
 assert(fabsf(r.target[2]-k*(-.8660254f*1.2f+.4f+.65f))<.01f);
 assert(strstr(telemetry,"V=1.200/-0.800/5.000") && strstr(telemetry,"fw=full1"));
 assert(strstr(telemetry,",ground=2,oledbusy=3,m1raw="));
 assert(strstr(telemetry,",side=2,m2rev=12,"));
 assert(strstr(telemetry,",fwdr=4,"));
 assert(strstr(telemetry,",br=1,roll=0,"));
 assert(strstr(telemetry,",track=5,"));
 assert(strstr(telemetry,",wd=200/0,hold=0,") && strstr(telemetry,",fault=0,"));
 assert(strstr(telemetry,",lift=0,") && strstr(telemetry,",gcal=3,"));
 assert(strstr(telemetry,",m2raw=4294967291,m2dir=12345678,"));
#if defined(IMU_FREERTOS)
 assert(strstr(telemetry,",rtos=1,izn=201,izage=2,izmax=6,izto=1,"));
 assert(strlen(telemetry)<576); // 50 ms at 115200 baud, 8N1
#else
 assert(!strstr(telemetry,",rtos="));
#endif
 stop();
 send_frame("V,0,0,120.00000\n");
 r=advance(10);
 for(int i=0;i<3;i++){
  assert(r.target[i]>5000 && r.duty[i]==1 && r.ccr[i]==1000);
  simulated[i]=450;
 }
 r=advance(180);assert(r.ccr[1]==1000);
 send_frame("V,nan,0,0\n");off(advance(10));
 assert(Chassis_Expired());
 off(advance(2000));
 assert(strstr(telemetry,",wd=200/1,hold=0,"));
 assert(!Chassis_Command((Twist){1,0,0}));
 stop();
 assert(!Chassis_CommandAt((Twist){1,0,0},now_ms-250));
 memset(simulated,0,sizeof simulated);
 stop();
 const char *bad[]={"V,nan,0,0\n","V,0,inf,0\n","V,0,0,1e2\n","V,1,2,3,4\n",
 "V,0,,1\n","V,1234567890,1,0\n","LIFT,1,+1001\n","LIFT,3,+0100\n","LIFT,0,-1000\n",
 "CAL,A,101\n","CAL,A,01X\n","CAL,Z,100\n","CAL,C,1000\n","CAL,F,1\n",NULL};
 for(unsigned i=0;bad[i];i++){send_frame(bad[i]);off(advance(10));}
 const char *legacy[]={"TEST,FWD\n","TEST,REV,100\n","CAL,A,100\n","CAL,C,100\n",
   "CAL,F,99\n","LIFT,3,-1000\n","LIFT,2,+082\n","L600,1,-800\n","L600,1,+080\n",NULL};
 for(unsigned i=0;legacy[i];i++){
  send_frame(legacy[i]);
  off(advance(10));
  off(advance(60));
 }
 imu=IMU_OK;
 send_frame("M1B,+800\n");off(advance(10));
 for(int sign=-1;sign<=1;sign+=2){
  float baseline=0;
  for(int b=0;b<2;b++){
   char msg[16];snprintf(msg,sizeof msg,"M1%c,%+d\n",b?'B':'A',sign*250);
   send_frame(msg);
   simulated[0]=sign*240;
   r=advance(100);
   assert(r.target[0]==sign*250 && !r.ccr[1] && !r.ccr[2]);
   assert(r.ccr[0]*sign>0 && r.ccr[0]*sign<=150);
   if(!b) baseline=fabsf(r.duty[0]);
   else if(sign>0) assert(fabsf(r.duty[0])>baseline);
   else assert(fabsf(r.duty[0])==baseline);
   r=advance(300);
   static float late;
   if(!b) late=fabsf(r.duty[0]); else assert(fabsf(r.duty[0])>late);
   off(advance(200));
   simulated[0]=0;off(advance(10));
  }
 }
 send_frame("M1B,+350\n");advance(20);imu=IMU_ERROR;
 assert(Chassis_Command((Twist){1,0,0}));
 assert(advance(10).target[1]>0);stop();
 send_frame("M1A,-250\n");assert(advance(10).target[0]==-250);stop();
 imu=IMU_CAL;off(advance(10));send_frame("M1B,+350\n");assert(advance(200).target[0]==350);imu=IMU_ERROR;stop();
 send_frame("M1B,+250\n");advance(10);pulses=100;
 r=advance(10);assert(r.ccr[0]>0);off(advance(600));
 puts("PASS actual C controller with simulated peripherals: commands, PID, PWM, timeout, pulses");
}


