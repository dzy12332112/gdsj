#include "main.h"
#include "encoder.h"
#include "config.h"

extern TIM_HandleTypeDef htim2,htim3,htim8;
typedef struct {
 TIM_HandleTypeDef *timer;
 GPIO_TypeDef *port;
 uint16_t dir,pulse;
 IRQn_Type irq;
 uint32_t af;
} Input;
// PCB sockets 1/2/3 carry nets E4/E2/E1. E3 (PD12/PD13) is socket 4.
static const Input inputs[3]={
 {&htim8,GPIOC,GPIO_PIN_6,GPIO_PIN_7,TIM8_CC_IRQn,GPIO_AF3_TIM8},
 {&htim3,GPIOA,GPIO_PIN_6,GPIO_PIN_7,EXTI9_5_IRQn,GPIO_AF2_TIM3},
 {&htim2,GPIOA,GPIO_PIN_0,GPIO_PIN_1,EXTI0_IRQn,GPIO_AF1_TIM2}
};
static volatile uint16_t last[3];
static volatile uint32_t total[3];
static volatile uint8_t positive[3];
static uint32_t previous[3],last_us;
static uint32_t m1_pulses;
static uint16_t m1_last;
uint32_t Encoder_M1Pulses(void){return m1_pulses;}
static uint16_t m2_last;
static volatile uint32_t m2_dir_events;
static uint32_t m2_pulses,m2_dir_snapshot;
uint32_t Encoder_M2Pulses(void){return m2_pulses;}
uint32_t Encoder_M2DirectionEdges(void){return m2_dir_snapshot;}

// 定时器只向上计数。方向变化时先结算旧方向，周期读取时也结算一次。
static void collect(unsigned i){
 const Input *in=&inputs[i];
 uint16_t now=(uint16_t)__HAL_TIM_GET_COUNTER(in->timer);
 uint16_t n=(uint16_t)(now-last[i]); // 三路ARR均为65535
 last[i]=now;
 if(positive[i]) total[i]+=n;
 else total[i]-=n;
 positive[i]=(in->port->IDR & in->dir)!=0;
}
static void direction_irq(unsigned i){
 uint16_t pin=inputs[i].dir;
 if(__HAL_GPIO_EXTI_GET_IT(pin)){
  __HAL_GPIO_EXTI_CLEAR_IT(pin);
  if(i==1) ++m2_dir_events;
  collect(i);
 }
}
// PC6 and PA6 cannot both select EXTI6. Use TIM8 CH1 capture on both
// PC6 edges, leaving PA6 on EXTI6. CH2 remains the external pulse clock.
void TIM8_CC_IRQHandler(void){
 if(__HAL_TIM_GET_FLAG(&htim8,TIM_FLAG_CC1)){
  __HAL_TIM_CLEAR_FLAG(&htim8,TIM_FLAG_CC1|TIM_FLAG_CC1OF);
  collect(0);
 }
}
void EXTI0_IRQHandler(void){direction_irq(2);}
void EXTI9_5_IRQHandler(void){direction_irq(1);}

void Encoder_Init(void){
 TIM_ClockConfigTypeDef clk={0};
 clk.ClockSource=TIM_CLOCKSOURCE_TI2;
 clk.ClockPolarity=TIM_CLOCKPOLARITY_RISING;
 for(unsigned i=0;i<3;i++){
  const Input *in=&inputs[i];
  // Keep the spike filter on PA1, now connected to the rear left wheel.
  clk.ClockFilter=in->timer==&htim2 ? 12U : 4U;
  // 保留CubeMX给B脚配置的CH2复用，运行时把正交模式切换为TI2外部时钟。
  GPIO_InitTypeDef pin={0};
  pin.Alternate=in->af;
  pin.Mode=i==0 ? GPIO_MODE_AF_PP : GPIO_MODE_IT_RISING_FALLING;
  pin.Pull=GPIO_PULLUP;
  pin.Pin=in->dir;
  HAL_GPIO_Init(in->port,&pin);
  pin.Mode=GPIO_MODE_AF_PP;
  pin.Pin=in->pulse;
  HAL_GPIO_Init(in->port,&pin);
  if(HAL_TIM_ConfigClockSource(in->timer,&clk)!=HAL_OK) Error_Handler();
  __HAL_TIM_SET_COUNTER(in->timer,0);
  if(i==0){
   TIM_IC_InitTypeDef ic={0};
   ic.ICSelection=TIM_ICSELECTION_DIRECTTI;
   ic.ICPolarity=TIM_ICPOLARITY_BOTHEDGE;
   ic.ICPrescaler=TIM_ICPSC_DIV1;
   ic.ICFilter=4;
   if(HAL_TIM_IC_ConfigChannel(&htim8,&ic,TIM_CHANNEL_1)!=HAL_OK) Error_Handler();
   __HAL_TIM_CLEAR_FLAG(&htim8,TIM_FLAG_CC1|TIM_FLAG_CC1OF);
  }else{
   __HAL_GPIO_EXTI_CLEAR_IT(in->dir);
  }
  positive[i]=(in->port->IDR & in->dir)!=0;
  HAL_NVIC_SetPriority(in->irq,4,0);
  HAL_NVIC_EnableIRQ(in->irq);
  if(i==0){
   if(HAL_TIM_IC_Start_IT(&htim8,TIM_CHANNEL_1)!=HAL_OK) Error_Handler();
  }else if(HAL_TIM_Base_Start(in->timer)!=HAL_OK) Error_Handler();
 }
 // TIM5为内部32位微秒时基，无外部引脚。APB1分频4，定时器时钟为PCLK1的2倍。
 __HAL_RCC_TIM5_CLK_ENABLE();
 TIM5->PSC=2U*HAL_RCC_GetPCLK1Freq()/1000000U-1U;
 TIM5->ARR=0xFFFFFFFFU;
 TIM5->EGR=TIM_EGR_UG;
 TIM5->SR=0;
 TIM5->CR1=TIM_CR1_CEN;
 last_us=TIM5->CNT;
}

int32_t Encoder_Raw(unsigned i){
 if(i>=3) return 0;
 uint32_t mask=__get_PRIMASK();
 __disable_irq();
 collect(i);
 uint32_t value=total[i];
 __set_PRIMASK(mask);
 return (int32_t)value;
}

// 同一时刻读取三路，返回实际时间间隔（秒），同时用于测速和位置积分。
float Encoder_Sample(float rpm[3],int32_t delta[3]){
 static const int sign[3]=ENC_SIGNS;
 static const float counts[3]=WHEEL_COUNTS;
 uint32_t snapshot[3];
 uint32_t mask=__get_PRIMASK();
 __disable_irq();
 uint32_t now=TIM5->CNT;
 for(unsigned i=0;i<3;i++){
  collect(i);
  snapshot[i]=total[i];
 }
 // Same TIM8 sample, before applying direction. One wrap per 10 ms is sufficient.
 m1_pulses+=(uint16_t)(last[0]-m1_last);
 m1_last=last[0];
 // Sample the two M2 inputs in the same critical section as signed counts.
 // EXTI activity is diagnostic only; it is not a substitute for wheel speed.
 m2_pulses+=(uint16_t)(last[1]-m2_last);
 m2_last=last[1];
 m2_dir_snapshot=m2_dir_events;
 __set_PRIMASK(mask);
 uint32_t us=now-last_us;
 last_us=now;
 float dt=us ? us*0.000001f : CONTROL_MS*0.001f;
 for(unsigned i=0;i<3;i++){
  delta[i]=(int32_t)(snapshot[i]-previous[i])*sign[i];
  previous[i]=snapshot[i];
  rpm[i]=delta[i]*60.f/(dt*counts[i]);
 }
 return dt;
}
