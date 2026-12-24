#include "battery.h"
#include "main.h"
#include "config.h"
#include <stdio.h>
#include <string.h>

extern ADC_HandleTypeDef hadc1;
extern I2C_HandleTypeDef hi2c3;
static uint8_t frame[8][128];
static uint16_t addr;
static uint32_t filtered;
static uint8_t valid;
static volatile uint32_t oled_busy;
uint32_t Battery_OledBusy(void){return oled_busy;}
static volatile int pin_mv=-1;
int Battery_PinMillivolts(void){return pin_mv;}

// 5x7 字符按列存放，电压和百分比放大显示。
static void label(int x,int y,const char *s,int scale){
 static const char keys[]="0123456789.V%ADC-";
 static const uint8_t font[][5]={
  {62,81,73,69,62},{0,66,127,64,0},{66,97,81,73,70},{33,65,69,75,49},
  {24,20,18,127,16},{39,69,69,69,57},{60,74,73,73,48},{1,113,9,5,3},
  {54,73,73,73,54},{6,73,73,41,30},{0,96,96,0,0},{31,32,64,32,31},
  {35,19,8,100,98},{126,17,17,17,126},{127,65,65,34,28},{62,65,65,65,34},
  {8,8,8,8,8}
 };
 for(;*s;s++,x+=6*scale){
  const char *p=strchr(keys,*s);
  if(!p) continue;
  for(int a=0;a<5*scale;a++) for(int b=0;b<7*scale;b++){
   if(x+a<128 && y+b<64 && (font[p-keys][a/scale] & (1U<<(b/scale))))
    frame[(y+b)/8][x+a]|=1U<<((y+b)%8);
  }
 }
}

// 两端限幅，按电压粗估电量，电机负载会影响读数。
static int percent(unsigned mv){
 if(mv<=BAT_EMPTY_MV) return 0;
 if(mv>=BAT_FULL_MV) return 100;
 return (mv-BAT_EMPTY_MV)*100U/(BAT_FULL_MV-BAT_EMPTY_MV);
}
static void draw(void){
 char buf[24];
 memset(frame,0,sizeof frame);
 if(!valid){ label(18,22,"ADC--",3); return; }
 unsigned pin=(filtered*BAT_VREF_MV+32760U)/65520U;
 int configured=BAT_DIVIDER>0.f;
 unsigned mv=configured?(unsigned)(pin*BAT_DIVIDER+0.5f):pin;
 int pct=configured?percent(mv):0;
 // 电池外框与十格电量条
 for(int x=9;x<113;x++){
  frame[0][x]=0xf0;
  frame[2][x]=0x0f;
  if(x<12 || x>=110) frame[1][x]=255;
 }
 for(int x=113;x<119;x++) frame[1][x]=255;
 for(int x=0;x<pct*94/100;x++) if(x%10<8) frame[1][14+x]=255;
 if(configured) snprintf(buf,sizeof buf,"%u%%",(unsigned)pct);
 else strcpy(buf,"ADC");
 label((128-18*(int)strlen(buf))/2,25,buf,3);
 unsigned cv=(mv+5)/10;
 snprintf(buf,sizeof buf,"%u.%02uV",cv/100,cv%100);
 label(30,49,buf,2);
}

// HAL waits up to 25 ms for BUSY before the caller's timeout applies.
// The OLED is optional. Never block velocity/IMU servicing on a busy bus.
static int oled_available(void){
 if(!__HAL_I2C_GET_FLAG(&hi2c3,I2C_FLAG_BUSY)) return 1;
 oled_busy++;
 return 0;
}
static int send_bytes(uint8_t control,uint8_t *p,unsigned n){
 if(!oled_available()) return 0;
 return HAL_I2C_Mem_Write(&hi2c3,addr,control,I2C_MEMADD_SIZE_8BIT,p,n,5)==HAL_OK;
}

void Battery_Task(void){
 static uint32_t sample,refresh,retry=150U;
 static uint8_t probe=0x3c;
 static uint8_t page_ready;
 static uint32_t last_transfer;
 static unsigned pos=1024;
 static uint8_t init[]={0xae,0xd5,0x80,0xa8,63,0xd3,0,0x40,0x8d,0x14,
  0x20,2,0xa1,0xc8,0xda,0x12,0x81,0x7f,0xd9,0xf1,0xdb,0x40,0xa4,0xa6,0xaf};
 uint32_t now=HAL_GetTick();
 if(now-sample>=20U){
  sample=now;
  int reading=-1;
  if(HAL_ADC_Start(&hadc1)==HAL_OK && HAL_ADC_PollForConversion(&hadc1,1)==HAL_OK){
   uint32_t raw=HAL_ADC_GetValue(&hadc1);
   reading=(int)((raw*BAT_VREF_MV+2047U)/4095U);
   if(raw>0 && raw<4095){
    // 16倍定点滤波，减小电机噪声引起的跳动。
    filtered=valid?filtered-(filtered+8U)/16U+raw:raw*16U;
    valid=1;
   }else valid=0;
  }else valid=0;
  HAL_ADC_Stop(&hadc1);
  pin_mv=reading;
 }
 // Leave time for the STOP condition to clear before testing BUSY again.
 if(now==last_transfer) return;
 if(!addr){
  if((int32_t)(now-retry)<0) return;
  retry=now+2000U;
  if(!oled_available()) return;
  // At most one probe per pass. Service serial and IMU between attempts.
  if(HAL_I2C_IsDeviceReady(&hi2c3,probe<<1,1,3)!=HAL_OK){
   if(probe==0x3c){probe=0x3d;retry=now+10U;}
   else probe=0x3c;
   return;
  }
  addr=probe<<1;
  probe=0x3c;
  if(!send_bytes(0,init,sizeof init)){addr=0;return;}
  last_transfer=HAL_GetTick();
  page_ready=0;
  pos=1024;
  refresh=now-500U;
  return;
 }
 if(pos>=1024){
  if(now-refresh<500U) return;
  refresh=now;
  draw();
  pos=0;
 }
 // 每轮只发16字节，屏幕断开时延迟重试。
 uint8_t page[]={0xb0U+pos/128,0,0x10};
 int select_page=(pos%128==0 && !page_ready);
 if(!(select_page ? send_bytes(0,page,3) : send_bytes(0x40,&frame[pos/128][pos%128],16))){
  addr=0;
  retry=now+2000U;
  return;
 }
 last_transfer=HAL_GetTick();
 page_ready=select_page;
 if(!select_page) pos+=16;
}
