// Exercise the production encoder ISR and sampler with independent inputs.
#include "main.h"
typedef unsigned IRQn_Type;
typedef struct {unsigned Pin,Mode,Pull,Alternate;} GPIO_InitTypeDef;
typedef struct {unsigned ClockSource,ClockPolarity,ClockFilter;} TIM_ClockConfigTypeDef;
typedef struct {unsigned ICSelection,ICPolarity,ICPrescaler,ICFilter;} TIM_IC_InitTypeDef;
static GPIO_TypeDef pa,pc;
static struct {uint32_t PSC,ARR,EGR,SR,CR1,CNT;} clock5;
static unsigned exti,flags,armed,started;
TIM_HandleTypeDef htim2,htim3,htim8;
#define GPIOA (&pa)
#define GPIOC (&pc)
#define TIM5 (&clock5)
#define GPIO_PIN_0 1
#define GPIO_PIN_1 2
#define GPIO_MODE_AF_PP 2
#define GPIO_MODE_IT_RISING_FALLING 3
#define GPIO_PULLUP 1
#define GPIO_AF1_TIM2 1
#define GPIO_AF2_TIM3 2
#define GPIO_AF3_TIM8 3
#define TIM8_CC_IRQn 1
#define EXTI9_5_IRQn 2
#define EXTI0_IRQn 4
#define TIM_FLAG_CC1 2
#define TIM_FLAG_CC1OF 512
#define TIM_CLOCKSOURCE_TI2 2
#define TIM_CLOCKPOLARITY_RISING 0
#define TIM_ICSELECTION_DIRECTTI 1
#define TIM_ICPOLARITY_BOTHEDGE 10
#define TIM_ICPSC_DIV1 0
#define TIM_EGR_UG 1
#define TIM_CR1_CEN 1
#define __HAL_TIM_GET_COUNTER(h) ((h)->ARR)
#define __HAL_TIM_SET_COUNTER(h,n) ((h)->ARR=(n))
#define __HAL_TIM_GET_FLAG(h,b) (flags&(b))
#define __HAL_TIM_CLEAR_FLAG(h,b) (flags&=~(b))
#define __HAL_GPIO_EXTI_GET_IT(b) (exti&(b))
#define __HAL_GPIO_EXTI_CLEAR_IT(b) (exti&=~(b))
#define HAL_NVIC_SetPriority(i,p,s) ((void)0)
#define HAL_NVIC_EnableIRQ(i) (armed|=(i))
#define __HAL_RCC_TIM5_CLK_ENABLE() ((void)0)
#define HAL_RCC_GetPCLK1Freq() 42000000U
#define __get_PRIMASK() 0
#define __set_PRIMASK(m) ((void)(m))
static void HAL_GPIO_Init(GPIO_TypeDef *p,GPIO_InitTypeDef *g){
 if(p==GPIOC){
  assert(g->Mode==GPIO_MODE_AF_PP && g->Alternate==3);
  assert(g->Pin==64 || g->Pin==128);
 }else{
  assert(p==GPIOA);
  if(g->Pin==1 || g->Pin==64) assert(g->Mode==GPIO_MODE_IT_RISING_FALLING);
  else assert(g->Mode==GPIO_MODE_AF_PP && ((g->Pin==2 && g->Alternate==1) ||
                                         (g->Pin==128 && g->Alternate==2)));
 }
}
static int HAL_TIM_ConfigClockSource(TIM_HandleTypeDef *t,TIM_ClockConfigTypeDef *c){
 assert(c->ClockSource==2 && c->ClockPolarity==0);
 assert(c->ClockFilter==(t==&htim2?12u:4u));
 return HAL_OK;
}
static int HAL_TIM_IC_ConfigChannel(TIM_HandleTypeDef *t,TIM_IC_InitTypeDef *ic,unsigned ch){
 assert(t==&htim8 && ch==TIM_CHANNEL_1 && ic->ICPolarity==TIM_ICPOLARITY_BOTHEDGE);
 return HAL_OK;
}
static int HAL_TIM_IC_Start_IT(TIM_HandleTypeDef *t,unsigned ch){
 assert(t==&htim8 && ch==TIM_CHANNEL_1);
 started|=1;
 return HAL_OK;
}
static int HAL_TIM_Base_Start(TIM_HandleTypeDef *t){
 assert(t==&htim2 || t==&htim3);
 started|=t==&htim3?2:4;
 return HAL_OK;
}
#include "../../Core/Src/encoder.c"
#include <stdio.h>
int main(void){
 Encoder_Init();
 assert(armed==7 && started==7);
 float rpm[3];
 int32_t d[3];
 htim8.ARR=11; htim3.ARR=22; htim2.ARR=33;
 clock5.CNT=10000;
 Encoder_Sample(rpm,d);
 assert(d[0]==11 && d[1]==22 && d[2]==33);
 // Both PA6 and PC6 reverse, with the PA6 IRQ still pending during TIM8.
 htim8.ARR+=2; htim3.ARR+=3; htim2.ARR+=4;
 pc.IDR=64; pa.IDR=65; flags=TIM_FLAG_CC1; exti=65;
 TIM8_CC_IRQHandler();
 assert(exti==65 && flags==0);
 EXTI9_5_IRQHandler();
 EXTI0_IRQHandler();
 assert(exti==0);
 htim8.ARR+=12; htim3.ARR+=23; htim2.ARR+=34;
 clock5.CNT+=10000;
 Encoder_Sample(rpm,d);
 assert(d[0]==-10 && d[1]==-20 && d[2]==-30);
 assert(Encoder_M1Pulses()==25 && Encoder_M2Pulses()==48);
 assert(Encoder_M2DirectionEdges()==1);
 puts("PASS sockets 1/2/3 = E4/E2/E1, independent direction interrupts");
}
