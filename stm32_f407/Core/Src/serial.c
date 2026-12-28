#include "main.h"
#include "config.h"
#include "serial.h"
#include "chassis.h"
#include "mpu6050.h"
#include "battery.h"
#if defined(IMU_FREERTOS)
#include "imu_rtos.h"
#endif
#include <stdio.h>
#include <string.h>
#include <math.h>
extern UART_HandleTypeDef huart2,huart3;
#if ENCODER_ONLY == 2
#include "encoder.h"
// 复用闭环的 B 上升沿硬件计数，每个车轮单向转满10圈后读取 CPR。
static uint32_t sent;
void Serial_Init(void){
 Encoder_Init();
 sent=HAL_GetTick();
}
void Serial_Task(void){
 static char line[160];
 uint32_t now=HAL_GetTick();
 if(now-sent<100U || huart3.gState!=HAL_UART_STATE_READY) return;
 sent=now;
 int pos=0;
 for(unsigned i=0;i<3;i++){
  int32_t c=Encoder_Raw(i);
  uint32_t mag=c<0 ? 0U-(uint32_t)c : (uint32_t)c;
  int n=snprintf(line+pos,sizeof line-pos,"M%u:C=%ld CPR=%lu.%lu%s",
                 i+1,(long)c,(unsigned long)(mag/10U),(unsigned long)(mag%10U),
                 i==2?"\r\n":" | ");
  if(n<=0 || n>=(int)sizeof line-pos) return;
  pos+=n;
 }
 HAL_UART_Transmit_IT(&huart3,(uint8_t*)line,pos);
}
#elif ENCODER_ONLY == 1
// 验线时直接采样 GPIO。PA6/7 和 PC6/7 共用 EXTI 线号，故用 TIM6 定时采样。
static volatile uint32_t edges[8];
static volatile int32_t net[4]; // 方向脉冲净计数，E4暂按同一接法测试
static volatile uint8_t levels;
static uint32_t sent;

// 每对低位为 A、高位为 B，依次为 E1、E2、E3、E4。
static uint8_t read_ab(void){
 uint32_t a=GPIOA->IDR, d=GPIOD->IDR, c=GPIOC->IDR;
 return (uint8_t)((a&3U) | ((a>>4)&12U) | ((d>>8)&48U) | (c&192U));
}

void TIM6_DAC_IRQHandler(void){
 if((TIM6->SR & TIM_SR_UIF)==0U) return;
 TIM6->SR=0U;
 uint8_t now=read_ab();
 uint8_t changed=now^levels;
 if(changed){
  // B(LSB)仅上升沿计一次，A(DIR)高加低减，方向翻转本身不计数。
  uint8_t rising=changed & now & 0xAAU;
  for(unsigned k=0;k<4;k++){
   if(rising & (2U<<(2*k))) net[k]+=(now & (1U<<(2*k))) ? 1 : -1;
  }
  levels=now;
  for(unsigned i=0;i<8;i++){
   if(changed & (1U<<i)) edges[i]++;
  }
 }
}

void Serial_Init(void){
 // 覆盖编码器复用模式，开启内部弱上拉，不启动 TIM2/3/4/8 解码。
 GPIO_InitTypeDef in={0};
 in.Mode=GPIO_MODE_INPUT;
 in.Pull=GPIO_PULLUP;
 in.Pin=GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_6|GPIO_PIN_7;
 HAL_GPIO_Init(GPIOA,&in);
 in.Pin=GPIO_PIN_12|GPIO_PIN_13;
 HAL_GPIO_Init(GPIOD,&in);
 in.Pin=GPIO_PIN_6|GPIO_PIN_7;
 HAL_GPIO_Init(GPIOC,&in);
 levels=read_ab();
 sent=HAL_GetTick();
 // APB1定时器时钟 84 MHz / 8400 = 10 kHz，每100微秒采样一次。
 __HAL_RCC_TIM6_CLK_ENABLE();
 TIM6->PSC=0U;
 TIM6->ARR=2U*HAL_RCC_GetPCLK1Freq()/10000U-1U;
 TIM6->EGR=TIM_EGR_UG;
 TIM6->SR=0U;
 HAL_NVIC_SetPriority(TIM6_DAC_IRQn,4,0);
 HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
 TIM6->DIER=TIM_DIER_UIE;
 TIM6->CR1=TIM_CR1_CEN;
}

void Serial_Task(void){
 static char line[320];
 int32_t position[4];
 uint32_t now=HAL_GetTick(), count[8];
 if(now-sent<100U || huart3.gState!=HAL_UART_STATE_READY) return;
 sent=now;
 __disable_irq();
 uint8_t bits=levels;
 for(unsigned i=0;i<4;i++) position[i]=net[i];
 for(unsigned i=0;i<8;i++) count[i]=edges[i];
 __enable_irq();
 // 每100ms发一行，A/B 是当前电平，NA/NB 是双边沿累计次数。
 int pos=0;
 for(int i=0;i<4;i++){
  int n=snprintf(line+pos,sizeof line-pos,"E%d:C=%ld A=%u B=%u NA=%lu NB=%lu%s",
    i+1,(long)position[i],(bits>>(2*i))&1U,(bits>>(2*i+1))&1U,
    (unsigned long)count[2*i],(unsigned long)count[2*i+1],i==3?"\r\n":" | ");
  if(n<=0 || n>=(int)sizeof line-pos) return;
  pos+=n;
 }
 HAL_UART_Transmit_IT(&huart3,(uint8_t*)line,pos);
}
#else
#if ROS_CH340
#define ROS_UART huart3
#define DBG_UART huart2
#else
#define ROS_UART huart2
#define DBG_UART huart3
#endif
// 串口接收诊断：字节、硬件异常、队列溢出、有效指令及坏帧计数
static volatile uint32_t rx_bytes,rx_errors,overruns,last_error;
static uint32_t accepted,rejected,cmd_ms;
static Twist requested;
static uint8_t byte_in;
static volatile uint8_t head,tail,bad,queue[256];
static volatile uint32_t received_ms[256];
static uint32_t sent;
static void arm(void){
 if(HAL_UART_Receive_IT(&ROS_UART,&byte_in,1)!=HAL_OK) bad=1;
}
void Serial_Init(void){sent=HAL_GetTick();arm();}
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *h){
 if(h!=&ROS_UART) return;
 uint8_t next=(uint8_t)(head+1);
 rx_bytes++;
 if(next==tail){overruns++;bad=1;}
 else{queue[head]=byte_in;received_ms[head]=HAL_GetTick();head=next;}
 arm();
}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *h){
 if(h!=&ROS_UART) return;
 rx_errors++;last_error=h->ErrorCode;
 bad=1;
 if(h->RxState==HAL_UART_STATE_READY) arm();
}
// 只接受带可选符号的十进制数，拒绝空字段、指数、NaN、Inf及多余字符
static int number(const char **src,char end,float *val){
 const char *p=*src;
 int neg=(*p=='-');
 if(neg||*p=='+') p++;
 float x=0,scale=1;
 int digits=0,dot=0;
 while(*p && *p!=end){
  char c=*p++;
  if(c=='.'&&!dot){dot=1;continue;}
  if(c<'0'||c>'9'||++digits>9) return 0;
  x=10*x+(c-'0');
  if(dot) scale*=10;
 }
 if(!digits||*p!=end) return 0;
 *val=(neg?-x:x)/scale;
 *src=p+1;
 return isfinite(*val);
}
static int parse(const char *s,Twist *v){
 if(s[0]!='V'||s[1]!=',') return 0;
 s+=2;
 return number(&s,',',&v->x) && number(&s,',',&v->y) && number(&s,0,&v->w);
}
// Explicit RPM comparison only. Old percentage commands must never be
// interpreted as RPM or bypass the controller.
static int m1_rpm(const char *line,unsigned len){
 if(len!=8 || (memcmp(line,"M1A,",4) && memcmp(line,"M1B,",4)) ||
    (line[4]!='+' && line[4]!='-')) return 0;
 int rpm=!memcmp(line+5,"250",3)?250:(!memcmp(line+5,"350",3)?350:0);
 return line[4]=='-' ? -rpm : rpm;
}
static void receive(void){
 static char line[64];
 static unsigned len,drop;
 static uint32_t last;
 for(int n=0;n<128;n++){
  if(bad){
   __disable_irq();tail=head;bad=0;__enable_irq();
   drop=1;len=0;
   if(ROS_UART.RxState==HAL_UART_STATE_READY) arm();
  }
  if(tail==head) break;
  uint32_t now=received_ms[tail];
  uint8_t c=queue[tail++];
  if(now-last>100U){len=0;drop=0;}
  last=now;
  if(c=='\n'){
   if(len && line[len-1]=='\r') len--;
   line[len]=0;
   Twist v;
   int rpm=m1_rpm(line,len);
   if(!drop && rpm){
    if(HAL_GetTick()-now>=CMD_TIMEOUT_MS || !Chassis_M1Test(rpm,line[2]=='B')) rejected++;
   }else if(!drop && parse(line,&v) && Chassis_CommandAt(v,now)){
    requested=v;accepted++;cmd_ms=now;
   }else rejected++;
   len=drop=0;
  }else if(!c||len>=sizeof(line)-1) drop=1;
  else if(!drop) line[len++]=(char)c;
 }
}
void Serial_Task(void){
 static char odom[640],debug[320];
 // 主循环异步观察 PE9/11/14 的电平。仅证明采样到过高或低，不测量驱动端电压。
 static unsigned high,low;
 uint32_t pe=GPIOE->IDR;
 unsigned pins=((pe>>9)&1U)|((pe>>10)&2U)|((pe>>12)&4U);
 high|=pins;
 low|=(~pins)&7U;
 receive();
 uint32_t now=HAL_GetTick();
 if(now-sent<50U) return;
 sent=now;
 Report r=ROS_UART.gState==HAL_UART_STATE_READY ? Chassis_OdomReport() : Chassis_Report();
 if(ROS_UART.gState==HAL_UART_STATE_READY){
  int n=snprintf(odom,sizeof odom,"O,%.4f,%.4f,%.4f\n",r.actual.x,r.actual.y,r.actual.w);
  // O 帧协议不变。另起一行上报控制器实际写入的占空比和编码器增量。
  if(n<=0 || n>=(int)sizeof odom) return;
  int used=snprintf(odom+n,sizeof odom-n,
    "D,rx=%lu,ok=%lu,bad=%lu,err=%lu,code=%lu,ov=%lu,age=%lu,V=%.3f/%.3f/%.3f,imu=%u,fault=%u,why=%u,try=%u,id68=%02X,id69=%02X,bus=%X/%X,scl=%u,sda=%u,cal=%u,sd=%.3f,up=%lu,lift=0,pk=%.1f/%.1f/%.1f,fw=full1,adc=%d,io=%u/%u,us=%lu,sum=%lu/%lu/%lu,wd=%u/%d,hold=0,dirtest=0,gcal=3,ccr=%d/%d/%d",
    (unsigned long)rx_bytes,(unsigned long)accepted,(unsigned long)rejected,
    (unsigned long)rx_errors,(unsigned long)last_error,(unsigned long)overruns,
    (unsigned long)(accepted?now-cmd_ms:0),requested.x,requested.y,requested.w,r.imu,r.fault,
    MPU6050_Diag(r.imu),MPU6050_ProbeCount(),MPU6050_Id(0),MPU6050_Id(1),
    MPU6050_BusError(0),MPU6050_BusError(1),
    (unsigned)HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_6),(unsigned)HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_7),
    MPU6050_Attempt(),MPU6050_CalStd(),(unsigned long)now,
    r.pulse_peak[0],r.pulse_peak[1],r.pulse_peak[2],Battery_PinMillivolts(),high,low,
    (unsigned long)r.sample_us,(unsigned long)r.total[0],(unsigned long)r.total[1],(unsigned long)r.total[2],
    CMD_TIMEOUT_MS,Chassis_Expired(),r.ccr[0],r.ccr[1],r.ccr[2]);
  high=low=0;
  if(used<=0 || used>=(int)sizeof odom-n) return;
  n+=used;
#if defined(IMU_FREERTOS)
  used=snprintf(odom+n,sizeof odom-n,",rtos=1,izn=%lu,izage=%lu,izmax=%lu,izto=%lu",
                (unsigned long)MPU6050_GoodSamples(),(unsigned long)MPU6050_AgeMs(),
                (unsigned long)MPU6050_MaxGapMs(),(unsigned long)ImuRTOS_Timeouts());
  if(used<=0 || used>=(int)sizeof odom-n) return;
  n+=used;
#endif
  used=snprintf(odom+n,sizeof odom-n,",enc=421,ack=0,track=5,side=2,m2rev=12,fwdr=4,br=1,roll=%u,ground=2,oledbusy=%lu,m1raw=%lu,m2raw=%lu,m2dir=%lu,m1rej=%lu",
                r.rolling,
                (unsigned long)Battery_OledBusy(),(unsigned long)r.m1_pulses,
                (unsigned long)r.m2_pulses,(unsigned long)r.m2_dir_edges,(unsigned long)r.m1_rejected);
  if(used<=0 || used>=(int)sizeof odom-n) return;
  n+=used;
  for(int i=0;i<3;i++){
   used=snprintf(odom+n,sizeof odom-n,",M%d=%.1f/%.1f/%.1f%%/%ld%c",
    i+1,r.target[i],r.rpm[i],100.f*r.duty[i],(long)r.count[i],i==2?'\n':' ');
   if(used<=0 || used>=(int)sizeof odom-n) return;
   n+=used;
  }
  // Keep the original complete frame when optional telemetry would push
  // the transmission beyond the 50 ms budget at 115200 baud.
  if(n<550){
   used=snprintf(odom+n-1,sizeof odom-n+1,",ir=%u,bs=%d/%d/%d\n",
      MPU6050_Recoveries(),r.stop_demand[0],r.stop_demand[1],r.stop_demand[2]);
   if(used>0 && n-1+used<570) n+=used-1;
   else odom[n-1]='\n';
  }
  if(n>0 && n<(int)sizeof odom) HAL_UART_Transmit_IT(&ROS_UART,(uint8_t*)odom,n);
 }
 if(DBG_UART.gState==HAL_UART_STATE_READY){
  // 调试口每50ms输出车体速度、相对起点位移及航向，后接原三轮调试数据
  int pos=snprintf(debug,sizeof debug,"vx=%.4f,vy=%.4f,x=%.4f,y=%.4f,yaw=%.4f imu=%u gz=%.4f err=%u n=%u attempt=%u sd=%.3f dt_us=%lu ",
                   r.actual.x,r.actual.y,r.pos_x,r.pos_y,r.yaw,r.imu,r.gyro_z,
                   MPU6050_Diag(r.imu),MPU6050_Samples(),
                   MPU6050_Attempt(),MPU6050_CalStd(),(unsigned long)r.dt_us);
  if(pos<=0 || pos>=(int)sizeof debug) return;
  for(int i=0;i<3;i++){
   int n=snprintf(debug+pos,sizeof debug-pos,"M%d:%.1f,%.1f,%.1f%%,%ld%c",
    i+1,r.target[i],r.rpm[i],100*r.duty[i],(long)r.count[i],i==2?'\n':' ');
   if(n<=0||n>=(int)sizeof debug-pos) return;
   pos+=n;
  }
  HAL_UART_Transmit_IT(&DBG_UART,(uint8_t*)debug,pos);
 }
}

#endif // ENCODER_ONLY
