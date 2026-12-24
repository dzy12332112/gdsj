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
static unsigned imu=IMU_OFF;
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
unsigned MPU6050_ReadZ(uint32_t t,float *v){ (void)t; *v=0; return imu; }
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
static void off(Report r){
 for(int i=0;i<3;i++) assert(r.target[i]==0 && r.duty[i]==0 && r.ccr[i]==0);
}
static void stop(void){
 send_frame("V,0,0,0\n"); off(advance(10));
}
static void test_loops(void){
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
  assert(Motor_Set(i,-sign)==0 && Motor_ReadPermille(i)==0);
  assert(Motor_Set(i,-sign)==-sign && Motor_ReadPermille(i)==-sign*1000);
  assert(Motor_Set(i,NAN)==0);
 }
}
int main(int argc,char **argv){
 Chassis_Init(); Serial_Init();
 off(advance(2400));
 if(argc>1){
  int reverse=!strcmp(argv[1],"reverse");
  send_frame("V,0,1,0\n");
  simulated[0]=reverse?-50:0;
  simulated[1]=simulated[2]=-40;
  Report f=advance(10+(reverse?REVERSE_FAULT_MS:STALL_FAULT_MS));
  assert(f.fault==(reverse?1u:4u)); off(f);
  send_frame("V,0,2,0\n");
  off(advance(10));
  printf("PASS %s latch\n",argv[1]); return 0;
 }
 test_loops();
 imu=IMU_CAL;send_frame("V,0,1,0\n");off(advance(10));
 stop();imu=IMU_OFF;
 send_frame("V,1.20,-0.80,5.00\r\n");
 Report r=advance(50);
 float k=60.f/(6.283185307f*WHEEL_R);
 assert(fabsf(r.target[0]-k*(-.8f+.13f*5))<.01f);
 assert(fabsf(r.target[1]-k*(.8660254f*1.2f+.4f+.65f))<.01f);
 assert(fabsf(r.target[2]-k*(-.8660254f*1.2f+.4f+.65f))<.01f);
 assert(strstr(telemetry,"V=1.200/-0.800/5.000") && strstr(telemetry,"fw=full1"));
 assert(strstr(telemetry,",ground=2,oledbusy=3,m1raw="));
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
 r=advance(430); assert(!r.expired && !r.fault && r.ccr[1]==1000);
 r=advance(10); assert(r.expired); off(r);
 memset(simulated,0,sizeof simulated);
 stop();
 const char *bad[]={"V,nan,0,0\n","V,0,inf,0\n","V,0,0,1e2\n","V,1,2,3,4\n",
 "V,0,,1\n","V,1234567890,1,0\n","LIFT,1,+1001\n","LIFT,3,+0100\n","LIFT,0,-1000\n",
 "CAL,A,101\n","CAL,A,01X\n","CAL,Z,100\n","CAL,C,1000\n","CAL,F,1\n",NULL};
 for(unsigned i=0;bad[i];i++){send_frame(bad[i]);off(advance(10));}
 send_frame("TEST,FWD\n");r=advance(10);
 for(int i=0;i<3;i++)assert(r.ccr[i]==150);
 off(advance(240));
 send_frame("TEST,REV,100\n");r=advance(10);
 for(int i=0;i<3;i++)assert(r.ccr[i]==-1000);
 off(advance(240));
 send_frame("CAL,A,100\n");r=advance(10);
 for(int i=0;i<3;i++)assert(r.ccr[i]==1000);
 off(advance(390));
 send_frame("CAL,C,100\n");r=advance(10);
 for(int i=0;i<3;i++)assert(r.ccr[i]==-1000);
 stop();
 send_frame("CAL,F,99\n");r=advance(10);
 assert(!r.ccr[0] && r.ccr[1]==990 && r.ccr[2]==-990);stop();
 send_frame("LIFT,3,-1000\n");r=advance(10);
 assert(!r.ccr[0] && !r.ccr[1] && r.ccr[2]==-1000);stop();
 send_frame("LIFT,2,+082\n");r=advance(10);
 assert(!r.ccr[0] && abs(r.ccr[1]-82)<=1 && !r.ccr[2]);off(advance(390));
 send_frame("L600,1,-800\n");simulated[0]=-800;r=advance(590);
 assert(abs(r.ccr[0]+800)<=1 && !r.ccr[1] && !r.ccr[2]);off(advance(10));
 simulated[0]=0;off(advance(20));
 send_frame("L600,1,+080\n");off(advance(150));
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
 assert(advance(10).target[0]==350);stop();
 send_frame("M1A,-250\n");assert(advance(10).target[0]==-250);stop();
 imu=IMU_CAL;off(advance(10));send_frame("M1B,+350\n");off(advance(10));imu=IMU_ERROR;off(advance(10));
 send_frame("M1B,+250\n");advance(10);pulses=100;
 r=advance(10);off(r);assert(r.fault==7);
 puts("PASS actual C controller with simulated peripherals: commands, PID, PWM, timeout, pulses");
}


