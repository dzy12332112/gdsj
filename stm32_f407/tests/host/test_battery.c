/* Compile as a single TU with -Itests/host -ICore/Inc to model I2C3 and ADC. */
#include "main.h"
#include <stdio.h>
typedef int ADC_HandleTypeDef;
typedef int I2C_HandleTypeDef;
ADC_HandleTypeDef hadc1;
I2C_HandleTypeDef hi2c3;
uint32_t now_ms;
static int busy, probes, pages, chunks, reads;
#define I2C_FLAG_BUSY 1
#define I2C_MEMADD_SIZE_8BIT 1
#define __HAL_I2C_GET_FLAG(handle,flag) (busy)
#define HAL_ADC_Start(h) (HAL_OK)
#define HAL_ADC_PollForConversion(h,t) (HAL_OK)
#define HAL_ADC_GetValue(h) (reads++,1450U)
#define HAL_ADC_Stop(h) ((void)0)

static int HAL_I2C_IsDeviceReady(I2C_HandleTypeDef *h,int addr,int tries,int timeout){
 assert(!busy && h==&hi2c3 && tries==1 && timeout==3);
 ++probes;
 return addr==(0x3d<<1) ? HAL_OK : 1;
}
static int HAL_I2C_Mem_Write(I2C_HandleTypeDef *h,int addr,int ctrl,int bytes,
                            uint8_t *buf,unsigned n,int timeout){
 assert(!busy && h==&hi2c3 && addr==(0x3d<<1) && bytes==1 && timeout==5);
 if(ctrl==0x40){assert(n==16 && pages==chunks/8+1);++chunks;}
 else if(n==3){assert(buf[0]==0xb0+pages && pages*8==chunks);++pages;}
 else assert(buf[0]==0xae);
 return HAL_OK;
}

#include "../../Core/Src/battery.c"

static void until(uint32_t end){
 while(now_ms<end){++now_ms; Battery_Task();}
}
int main(void){
 busy=1;
 until(4150);
 assert(probes==0 && Battery_OledBusy()==3 && reads==207);
 assert(Battery_PinMillivolts()>0);
 busy=0;
 until(6150);
 assert(probes==1);
 until(6160);
 assert(probes==2);
 until(6260);
 assert(pages==8 && chunks==64);
 busy=1;
 until(6700);
 assert(Battery_OledBusy()==4 && probes==2);
 puts("PASS busy OLED, ADC continuity, address selection and complete display frame");
}
