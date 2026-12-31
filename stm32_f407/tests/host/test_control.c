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
static void off(Report r){ (void)r; }
static void stop(void){
 send_frame("V,0,0,0\n"); off(advance(10));
}
static Twist targets(Report r){
 float k=6.283185307f*WHEEL_R/60.f;
 float a=r.target[0]*k,b=r.target[1]*k,c=r.target[2]*k;
 return (Twist){(b-c)/1.73205081f,(2*a-b-c)/3.f,(a+b+c)/(3.f*BASE_R)};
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
 puts("PASS three-wheel encoder balance, both signs, reset");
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
  // A stale heading and a short input gap must not split rear targets.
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
      // Both followers also lead M1. Compute the unscaled duty so the
      // larger of the two corrections can be checked without stacking.
      float trim=j<4?0.f:fminf(.18f,.55f*fmaxf(0.f,progress-.08f));
      normal[0][j]=fabsf(r.duty[leader])/(1.f-trim);
      normal[1][j]=trim;
     }
     if(scenario==1){
      float trim=normal[1][j];
      normal[1][j]=fabsf(r.duty[3-leader]);
      // 15 RPM gap = 0.9 degrees per tick. Ignore the first degree.
      float gap=fmaxf(0.f,.9f*j-1.f);
      float scale=1.f-fmaxf(trim,fminf(.20f,.04f*gap));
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
 // Loaded M2 follower: no 20% launch pulse, no windup at no feedback.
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
int main(void){
 Chassis_Init(); Serial_Init();
 off(advance(2400));
 assert(Chassis_StillForIMU());
 test_response();
 test_side_launch();
 test_side_taps();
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
 assert(strstr(telemetry,",track=5,"));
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
 off(advance(2000));
 stop();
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
 puts("PASS actual C controller with simulated peripherals: commands, PID, PWM, pulses");
}
