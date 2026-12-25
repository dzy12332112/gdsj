// Compile this single translation unit against the host HAL and task mocks.
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>
#include <math.h>
enum {HAL_ERROR=1,HAL_BUSY,HAL_TIMEOUT,I2C_FLAG_BUSY,I2C_CR1_SWRST=1,
      I2C_MEMADD_SIZE_8BIT=1,I2C1_EV_IRQn=0,I2C1_ER_IRQn=1};
typedef struct {unsigned CR1;} Registers;
typedef struct {Registers *Instance;} I2C_HandleTypeDef;
static Registers regs;
I2C_HandleTypeDef hi2c1={&regs};
static I2C_HandleTypeDef other;
uint32_t now_ms;
static unsigned resets,mask,cleared,starts,writes;
static int16_t raw;
static int quiet=1,changed;
int Chassis_StillForIMU(void){return quiet;}
static const unsigned pairs[][2]={{0x6B,1},{0x6C,0},{0x1A,3},{0x1B,0x18},{0x19,4}};
enum Mode {NORMAL,NO_IRQ,NACK,REJECT};
static enum Mode mode;
#define __HAL_I2C_GET_FLAG(h,f) busy
#define __HAL_I2C_DISABLE_IT(h,f) ((void)0)
#define __HAL_I2C_ENABLE(h) ((void)0)
#define __HAL_I2C_DISABLE(h) ((void)0)
#define SET_BIT(r,m) ((r)|=(m))
#define HAL_I2C_GetError(h) 0
#define HAL_I2C_EV_IRQHandler(h) ((void)0)
#define HAL_I2C_ER_IRQHandler(h) ((void)0)
static void HAL_NVIC_DisableIRQ(unsigned irq){mask|=1U<<irq;}
static void HAL_NVIC_ClearPendingIRQ(unsigned irq){assert(mask==3);cleared|=1U<<irq;}
static void HAL_NVIC_EnableIRQ(unsigned irq){assert(cleared==3);mask&=~(1U<<irq);}
static int HAL_I2C_Init(I2C_HandleTypeDef *h){
 assert(h==&hi2c1);
 ++resets;
 return HAL_OK;
}
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *);
void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef *);
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *);
static int HAL_I2C_Mem_Read_IT(I2C_HandleTypeDef *h,unsigned addr,unsigned reg,
                               unsigned width,uint8_t *buf,unsigned n){
 assert(!mask && !busy && h==&hi2c1 && (addr==0xd0 || addr==0xd2) && width==1);
 ++starts;
 HAL_I2C_MemRxCpltCallback(&other);
 assert(!tokens);
 if(mode==REJECT) return HAL_BUSY;
 if(mode==NO_IRQ) return HAL_OK;
 if(mode==NACK){HAL_I2C_ErrorCallback(h);return HAL_OK;}
 if(reg==0x75){assert(n==1);buf[0]=0x68;}
 else if(n==1){
  unsigned i=0;
  while(i<5 && reg!=pairs[i][0]) ++i;
  assert(i<5);
  buf[0]=changed ? 0 : pairs[i][1];
 }
 else{
  assert(reg==0x47 && n==2);
  buf[0]=((uint16_t)raw)>>8;
  buf[1]=(uint8_t)raw;
 }
 HAL_I2C_MemRxCpltCallback(h);
 return HAL_OK;
}
static int HAL_I2C_Mem_Write_IT(I2C_HandleTypeDef *h,unsigned addr,unsigned reg,
                                unsigned width,uint8_t *buf,unsigned n){
 assert(!mask && !busy && h==&hi2c1 && addr==0xd0 && width==1 && n==1);
 assert(quiet && reg==pairs[writes%5][0] && *buf==pairs[writes%5][1]);
 ++writes;
 HAL_I2C_MemTxCpltCallback(h);
 return HAL_OK;
}
#include "../../RTOS/imu_i2c.c"
#include "../../Core/Src/mpu6050.c"

static void steps(unsigned n){
 while(n--){now_ms+=5;MPU6050_Task();}
}

int main(void){
 uint8_t out[2]={0x42,0};
 assert(ImuRTOS_Transfer(0xd0,0x47,out,3,0)==HAL_ERROR);
 busy=2;
 assert(ImuRTOS_Transfer(0xd0,0x47,out,2,0)==HAL_BUSY && !starts && delays==1);
 busy=1;
 mode=NO_IRQ;
 assert(ImuRTOS_Transfer(0xd0,0x47,out,2,0)==HAL_TIMEOUT);
 assert(delays==2 && resets==1 && mask==0 && cleared==3 && out[0]==0x42);
 HAL_I2C_MemRxCpltCallback(&hi2c1);
 assert(!tokens && ImuRTOS_Timeouts()==1);
 mode=NACK;
 assert(ImuRTOS_Transfer(0xd0,0x47,out,2,0)==HAL_ERROR && out[0]==0x42);
 mode=REJECT;
 assert(ImuRTOS_Transfer(0xd0,0x47,out,2,0)==HAL_BUSY && !tokens);
 mode=NORMAL;
 raw=0x1234;
 assert(ImuRTOS_Transfer(0xd0,0x47,out,2,0)==HAL_OK && out[0]==0x12 && out[1]==0x34);

 now_ms=UINT32_MAX-2200;
 MPU6050_Init();
 now_ms+=200;
 MPU6050_Task();
 assert(writes==5 && MPU6050_Id(0)==0x68);
 now_ms+=IMU_SETTLE_MS;
 raw=0;
 for(int k=0;k<200;k++){MPU6050_Task();now_ms+=5;}
 float w;
 assert(MPU6050_ReadZ(now_ms,&w)==IMU_OK && w==0 && MPU6050_AgeMs()==5);
 raw=-164;
 MPU6050_Task();
 assert(MPU6050_ReadZ(now_ms,&w)==IMU_OK && fabsf(w-.1745329f)<.00001f);
 assert(MPU6050_GoodSamples()==2 && MPU6050_MaxGapMs()==5);
 now_ms+=31;
 assert(MPU6050_ReadZ(now_ms,&w)==IMU_ERROR && w==0 && MPU6050_Diag(IMU_ERROR)==6);
 MPU6050_Task();
 assert(MPU6050_ReadZ(now_ms,&w)==IMU_OK && MPU6050_MaxGapMs()==31);
 mode=NO_IRQ;
 for(int k=0;k<3;k++){now_ms+=5;MPU6050_Task();}
 assert(MPU6050_ReadZ(now_ms,&w)==IMU_ERROR && w==0 && MPU6050_Diag(IMU_ERROR)==3);
 assert(ImuRTOS_Timeouts()==4 && !tokens && !mask);
 quiet=0;
 mode=NORMAL;
 steps(29);
 assert(state==IMU_ERROR && writes==5);
 steps(1);
 assert(MPU6050_ReadZ(now_ms,&w)==IMU_OK && fabsf(w-.1745329f)<.00001f);
 assert(MPU6050_Recoveries()==1 && !reason && writes==5);

 // Power/config change cannot rejoin in motion. No reads after the
 // mismatch, and a partial stationary calibration must be discarded.
 mode=NACK; steps(3); mode=NORMAL; changed=1; steps(25);
 unsigned n=starts;
 steps(500);
 assert(state==IMU_ERROR && starts==n);
 changed=0;quiet=1;steps(380);
 assert(state==IMU_CAL && samples>0 && writes==10);
 quiet=0;steps(1);
 assert(state==IMU_ERROR && reason==8);
 quiet=1;raw=16;steps(960);
 assert(state==IMU_OK && rate==0 && recoveries==2 && writes==15);

 // Failed boot vibration calibration (why=4) must recover automatically.
 MPU6050_Init();
 for(unsigned k=0;k<1600 && state!=IMU_ERROR;k++){
  raw=k%2 ? 75 : -75;steps(1);
 }
 assert(reason==4 && attempt==5 && cal_std>IMU_MAX_STD_DPS && !can_rejoin);
 quiet=0;n=starts;steps(600);
 assert(starts==n && state==IMU_ERROR);
 quiet=1;raw=0;steps(560);
 assert(state==IMU_OK && rate==0 && recoveries==1);

 // Absent device across multiple probe cycles and tick wrap.
 now_ms=UINT32_MAX-1600; MPU6050_Init(); mode=NACK;steps(900);
 assert(state==IMU_ERROR && reason==7 && probes==6);
 mode=NORMAL;steps(960);
 assert(state==IMU_OK && recoveries==1 && !reason);
 mode=NACK;steps(3);mode=NORMAL;quiet=0;now_ms+=IMU_REJOIN_MS+1;
 steps(50);assert(state==IMU_ERROR && !can_rejoin);
 quiet=1;steps(560);assert(state==IMU_OK && recoveries==2);
 puts("PASS warm rejoin, configuration check, motion abort, noise, probe and retry");
 puts("PASS interrupt transfer, timeout, IRQ isolation, calibration, tick wrap and IMU fallback");
}
