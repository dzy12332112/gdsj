#pragma once
#include <stdint.h>
enum { IMU_OFF=0, IMU_CAL=1, IMU_OK=2, IMU_ERROR=3 };
// 调试码：1配置写失败，2校准超时，3连续读失败，4振动，5零偏过大，6数据过期，7未识别，8校准时未静止
unsigned MPU6050_Diag(unsigned status);
unsigned MPU6050_Recoveries(void);
unsigned MPU6050_Samples(void);
unsigned MPU6050_Attempt(void);
float MPU6050_CalStd(void);
void MPU6050_Init(void);
void MPU6050_Task(void);
unsigned MPU6050_ReadZ(uint32_t now,float *wz);
#if defined(IMU_FREERTOS)
uint32_t MPU6050_GoodSamples(void);
uint32_t MPU6050_AgeMs(void);
uint32_t MPU6050_MaxGapMs(void);
#endif

unsigned MPU6050_ProbeCount(void);
unsigned MPU6050_Id(unsigned i);
unsigned MPU6050_BusError(unsigned i);
