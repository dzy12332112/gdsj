#include "main.h"
#include "motor.h"
#include "config.h"
#include <math.h>

extern TIM_HandleTypeDef htim1;
static const uint32_t channel[]={TIM_CHANNEL_1,TIM_CHANNEL_2,TIM_CHANNEL_4};
static const uint16_t dir_pin[]={GPIO_PIN_14,GPIO_PIN_15,GPIO_PIN_9};
static const uint32_t polarity[]={TIM_CCER_CC1P,TIM_CCER_CC2P,TIM_CCER_CC4P};
static int last[3];

void Motor_Init(void){
 for(unsigned i=0;i<3;i++){
  HAL_GPIO_WritePin(GPIOB,dir_pin[i],GPIO_PIN_RESET);
  CLEAR_BIT(TIM1->CCER,polarity[i]);
  __HAL_TIM_SET_COMPARE(&htim1,channel[i],0);
  last[i]=0;
  if(HAL_TIM_PWM_Start(&htim1,channel[i])!=HAL_OK) Error_Handler();
 }
}

// 独立 PWM + DIR：PWM1 始终高有效，只有方向脚改变电平。
// 换向时先输出一个控制周期的零占空比，再切换 DIR 并恢复 PWM。
float Motor_Set(unsigned i,float duty){
 static const int sign[3]=MOTOR_SIGNS;
 if(i>=3) return 0;
 const float cap=PWM_BENCH_TEST ? BENCH_CAP : MAX_DUTY;
 if(!isfinite(duty)) duty=0;
 duty=fminf(cap,fmaxf(-cap,duty*sign[i]));
 int dir=(duty>0)-(duty<0);
 if(last[i]*dir<0) dir=0;
 if(!dir){
  // CCR=0 在下个 PWM 更新事件生效。保持 DIR，避免停机时短暂反向。
  __HAL_TIM_SET_COMPARE(&htim1,channel[i],0);
  last[i]=0;
  return 0;
 }
 if(!last[i])
  HAL_GPIO_WritePin(GPIOB,dir_pin[i],dir<0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
 last[i]=dir;
 uint32_t ticks=__HAL_TIM_GET_AUTORELOAD(&htim1)+1U;
 __HAL_TIM_SET_COMPARE(&htim1,channel[i],(uint32_t)(ticks*fabsf(duty)));
 return duty;
}

// 按 DIR 引脚回读带符号占空比。2000 表示极性或方向异常。
int Motor_ReadPermille(unsigned i){
 if(i>=3) return 0;
 int reverse=(GPIOB->IDR & dir_pin[i])!=0;
 if((TIM1->CCER & polarity[i]) || (last[i] && reverse!=(last[i]<0))) return 2000;
 uint32_t ccr=__HAL_TIM_GET_COMPARE(&htim1,channel[i]);
 int value=(int)(ccr*1000U/(__HAL_TIM_GET_AUTORELOAD(&htim1)+1U));
 return reverse ? -value : value;
}
