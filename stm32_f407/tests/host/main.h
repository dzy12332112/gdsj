#pragma once
/* Only for tests/host. No real serial port, timer, GPIO or motor is accessed. */
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <assert.h>
#if defined(IMU_FREERTOS)
typedef int HAL_StatusTypeDef;
#endif
typedef struct { unsigned RxState,gState,ErrorCode; } UART_HandleTypeDef;
typedef struct { uint32_t ARR,CCER,CCR[4]; } TIM_HandleTypeDef;
typedef struct { uint32_t IDR; } GPIO_TypeDef;
extern TIM_HandleTypeDef htim1;
extern GPIO_TypeDef pb,mock_pe;
extern uint32_t now_ms;
extern uint8_t *byte_dst;
extern char telemetry[640];
extern UART_HandleTypeDef huart2,huart3;
#define TIM1 (&htim1)
#define GPIOB (&pb)
#define GPIOE (&mock_pe)
#define HAL_OK 0
#define HAL_UART_STATE_READY 0U
#define GPIO_PIN_6 64u
#define GPIO_PIN_7 128u
#define GPIO_PIN_8 256u
#define GPIO_PIN_9 512u
#define GPIO_PIN_14 16384u
#define GPIO_PIN_15 32768u
#define GPIO_PIN_SET 1
#define GPIO_PIN_RESET 0
#define TIM_CHANNEL_1 0
#define TIM_CHANNEL_2 1
#define TIM_CHANNEL_3 2
#define TIM_CCER_CC1P 2U
#define TIM_CCER_CC2P 32U
#define TIM_CCER_CC3P 512U
#define CLEAR_BIT(reg,mask) ((reg)&=~(mask))
#define __HAL_TIM_GET_AUTORELOAD(h) ((h)->ARR)
#define __HAL_TIM_GET_COMPARE(h,c) ((h)->CCR[c])
#define __HAL_TIM_SET_COMPARE(h,c,v) ((h)->CCR[c]=(v))
#define HAL_TIM_PWM_Start(h,c) HAL_OK
#define HAL_GetTick() now_ms
#define __disable_irq() ((void)0)
#define __enable_irq() ((void)0)
#define Error_Handler() abort()
#define HAL_GPIO_ReadPin(p,b) (!!((p)->IDR & (b)))
static inline void HAL_GPIO_WritePin(GPIO_TypeDef *p,unsigned pin,int value){
 if(value) p->IDR|=pin;
 else p->IDR&=~pin;
}
static inline int HAL_UART_Receive_IT(UART_HandleTypeDef *h,uint8_t *p,unsigned n){
 assert(h==&huart3 && n==1); byte_dst=p; return HAL_OK;
}
static inline int HAL_UART_Transmit_IT(UART_HandleTypeDef *h,uint8_t *p,unsigned n){
 if(h==&huart3){
  assert(n<640);
  memcpy(telemetry,p,n);
  telemetry[n]=0;
 }
 return HAL_OK;
}
