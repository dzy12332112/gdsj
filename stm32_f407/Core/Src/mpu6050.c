#include "main.h"
#include "config.h"
#include "mpu6050.h"
#include "chassis.h"
#if defined(IMU_FREERTOS)
#include "imu_rtos.h"
#endif
#include <math.h>

extern I2C_HandleTypeDef hi2c1;
static uint16_t address;
static volatile unsigned state;
static volatile uint32_t stamp;
static volatile float rate;
static uint32_t begin;
#if defined(IMU_FREERTOS)
static volatile uint32_t good_samples,max_gap;
uint32_t MPU6050_AgeMs(void){
 uint32_t when=stamp;
 return state==IMU_OK ? HAL_GetTick()-when : UINT32_MAX;
}
uint32_t MPU6050_GoodSamples(void){return good_samples;}
uint32_t MPU6050_MaxGapMs(void){return max_gap;}
#else
static uint32_t last;
#endif
static volatile unsigned samples;
static unsigned errors;
static float bias,mean,m2;
static volatile unsigned reason,attempt;
static volatile float cal_std;
static volatile unsigned recoveries;
static unsigned recovering,can_rejoin,verified,clean;
static uint32_t failed_at,check_at,clean_at;
static const uint8_t setup[][2]={{0x6B,1},{0x6C,0},{0x1A,3},{0x1B,0x18},{0x19,4}};
unsigned MPU6050_Recoveries(void){return recoveries;}
unsigned MPU6050_Attempt(void){return attempt;}
float MPU6050_CalStd(void){return cal_std;}
unsigned MPU6050_Samples(void){return samples;}
// 串口读取最近一次采样诊断信息。
unsigned MPU6050_Diag(unsigned status){
 return status==IMU_ERROR && !reason ? 6U : reason;
}

static HAL_StatusTypeDef read_reg(uint8_t reg,uint8_t *buf,uint16_t n){
#if defined(IMU_FREERTOS)
 return ImuRTOS_Transfer(address,reg,buf,n,0);
#else
 return HAL_I2C_Mem_Read(&hi2c1,address,reg,I2C_MEMADD_SIZE_8BIT,buf,n,4);
#endif
}
static int write_reg(uint8_t reg,uint8_t val){
#if defined(IMU_FREERTOS)
 return ImuRTOS_Transfer(address,reg,&val,1,1)==HAL_OK;
#else
 return HAL_I2C_Mem_Write(&hi2c1,address,reg,I2C_MEMADD_SIZE_8BIT,&val,1,4)==HAL_OK;
#endif
}
// 记录两个地址最近一次探测结果。FF 表示没有成功读出 ID。
static volatile unsigned probes;
static unsigned probing;
static uint32_t probe_time;
static volatile uint8_t ids[2];
static volatile unsigned bus_err[2];
unsigned MPU6050_ProbeCount(void){return probes;}
unsigned MPU6050_Id(unsigned i){return ids[i];}
unsigned MPU6050_BusError(unsigned i){return bus_err[i];}
void MPU6050_Init(void){
#if defined(IMU_FREERTOS)
 good_samples=max_gap=0;
#endif
 probes=attempt=samples=reason=0;
 errors=recoveries=recovering=can_rejoin=verified=clean=0;
 ids[0]=ids[1]=0xff;
 probing=USE_MPU6050;
 probe_time=HAL_GetTick();
 // 探测期间保持校准状态，避免电机干扰。
 state=probing ? IMU_CAL : IMU_OFF;
}
static void fail(unsigned why){
 can_rejoin=why==3 && state==IMU_OK;
 failed_at=check_at=HAL_GetTick();
 recovering=1;
 verified=clean=probing=0;
 reason=why;
 state=IMU_ERROR;
}
static void probe(void){
 uint8_t id=0;
 reason=attempt=samples=0;
 cal_std=0;
 probes++;
 ids[0]=ids[1]=0xff;
 bus_err[0]=bus_err[1]=0;
 // HAL使用左移一位的地址。AD0只影响总线地址，不改变WHO_AM_I。
 for(unsigned a=0x68;a<=0x69;a++){
  address=(uint16_t)(a<<1);
  HAL_StatusTypeDef rc=read_reg(0x75,&id,1);
  if(rc!=HAL_OK){
   bus_err[a-0x68]=((unsigned)rc<<16)|HAL_I2C_GetError(&hi2c1);
   continue;
  }
  ids[a-0x68]=id;
  if(id!=0x68) continue;
  probing=0;
  // 唤醒、启用全部轴、42Hz低通、2000度/秒、200Hz采样
  for(unsigned i=0;i<sizeof setup/sizeof setup[0];i++)
   if(!write_reg(setup[i][0],setup[i][1])){fail(1);return;}
  attempt=1;
  samples=errors=0;
  mean=m2=0;
  begin=HAL_GetTick();
#if !defined(IMU_FREERTOS)
  last=begin;
#endif
  state=IMU_CAL;
  return;
 }
 reason=7;
 if(probes>=6U) fail(7);
}

static void publish(float z){
 float corrected=(z-bias)*GYRO_Z_SIGN;
 if(fabsf(corrected)<GYRO_DEAD_DPS) corrected=0;
 __disable_irq();
 rate=corrected*0.01745329252f;
 uint32_t published=HAL_GetTick();
#if defined(IMU_FREERTOS)
 if(good_samples && published-stamp>max_gap) max_gap=published-stamp;
 ++good_samples;
#endif
 if(recovering) ++recoveries;
 recovering=can_rejoin=errors=reason=0;
 stamp=published;
 state=IMU_OK;
 __enable_irq();
}

// A brief transfer failure need not discard a valid bias. During motion
// only read the original device. A reset/config change requires full calibration.
static void recover(uint32_t now){
 if(can_rejoin && now-stamp<=IMU_REJOIN_MS){
  uint8_t b[2];
  unsigned n=sizeof setup/sizeof setup[0];
  if(!verified && now-check_at<100U) return;
  if(verified<=n){
   unsigned reg=verified ? setup[verified-1][0] : 0x75;
   unsigned value=verified ? setup[verified-1][1] : 0x68;
   if(read_reg(reg,b,1)!=HAL_OK){verified=0;check_at=now;return;}
   if(b[0]!=value){can_rejoin=0;return;}
   ++verified;
   return;
  }
  if(clean && now-clean_at<5U) return;
  if(read_reg(0x47,b,2)!=HAL_OK){verified=clean=0;check_at=now;return;}
  if(now-clean_at>15U) clean=0;
  clean_at=now;
  if(++clean>=5 && HAL_GetTick()-stamp<=IMU_REJOIN_MS)
   publish((int16_t)(((uint16_t)b[0]<<8)|b[1])/16.4f);
  return;
 }
 can_rejoin=0;
 if(now-failed_at<IMU_RETRY_MS || !Chassis_StillForIMU()) return;
 probes=errors=reason=0;
 probing=1;
 probe_time=now;
 state=IMU_CAL;
}

// 采样由独立任务或主循环调度，控制中断只读缓存。运动中不重新校准。
void MPU6050_Task(void){
 uint32_t now=HAL_GetTick();
 uint8_t b[2];
 if(state==IMU_ERROR){recover(now);return;}
 if(state==IMU_CAL && recovering && !Chassis_StillForIMU()){fail(8);return;}
 if(probing){
  if(now-probe_time>=200U){
   probe_time=now;
   if(probes && __HAL_I2C_GET_FLAG(&hi2c1,I2C_FLAG_BUSY)){
    __HAL_I2C_ENABLE(&hi2c1);
    SET_BIT(hi2c1.Instance->CR1,I2C_CR1_SWRST);
    CLEAR_BIT(hi2c1.Instance->CR1,I2C_CR1_SWRST);
    if(HAL_I2C_Init(&hi2c1)!=HAL_OK){fail(1);return;}
   }
   probe();
  }
  return;
 }
 if(state!=IMU_CAL && state!=IMU_OK) return;
 if(state==IMU_CAL){
  uint32_t wait=attempt==1U ? IMU_SETTLE_MS : 100U;
  if(now-begin<wait) return;
  if(!Chassis_StillForIMU()){fail(8);return;}
  if(now-begin>wait+1600U){fail(2);return;}
 }
#if !defined(IMU_FREERTOS)
 if(now-last<5U) return;
 last=now;
#endif
 if(read_reg(0x47,b,2)!=HAL_OK){
  if(++errors>=3) fail(3);
  return;
 }
 errors=0;
 float z=(int16_t)(((uint16_t)b[0]<<8)|b[1])/16.4f;
 if(state==IMU_CAL){
  if(!Chassis_StillForIMU()){fail(8);return;}
  // 收集约1秒静止数据，振动明显则不采用该零偏。
  float diff=z-mean;
  mean+=diff/(float)(++samples);
  m2+=diff*(z-mean);
  if(samples<200U) return;
  // 保留最近一次完整窗口的标准差；失败窗口不参与下一次零偏计算。
  cal_std=sqrtf(fmaxf(0.f,m2/(samples-1U)));
  if(cal_std>IMU_MAX_STD_DPS){
   if(attempt<IMU_CAL_TRIES){
    attempt++;
    samples=0;
    mean=m2=0;
    begin=now;
    return;
   }
   fail(4);return;
  }
  if(fabsf(mean)>20.f){fail(5);return;}
  bias=mean;
 }
 publish(z);
}

unsigned MPU6050_ReadZ(uint32_t now,float *wz){
 *wz=0;
 if(state==IMU_OK){
  if(now-stamp>30U) return IMU_ERROR;
  *wz=rate;
 }
 return state;
}
