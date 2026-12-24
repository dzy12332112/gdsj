#include "imu_rtos.h"
#include "config.h"
#include "serial.h"
#include "battery.h"
#include "mpu6050.h"
#include "FreeRTOS.h"
#include "task.h"

#if ENCODER_ONLY || PWM_BENCH_TEST || BOOT_TEST
#error The IMU RTOS build requires normal command-driven chassis mode.
#endif
#if configTICK_RATE_HZ != 1000U || __NVIC_PRIO_BITS != configPRIO_BITS
#error Check SysTick and NVIC configuration for this board.
#endif

static StaticTask_t imu_tcb, serial_tcb, display_tcb, idle_tcb;
static StackType_t imu_stack[512], serial_stack[1536], display_stack[512];
static StackType_t idle_stack[configMINIMAL_STACK_SIZE];
void xPortSysTickHandler(void);

void ImuRTOS_Fatal(void){
 __disable_irq();
 CLEAR_BIT(TIM1->BDTR,TIM_BDTR_MOE);
 for(;;) {}
}
void vApplicationStackOverflowHook(TaskHandle_t task,char *name){
 (void)task;
 (void)name;
 ImuRTOS_Fatal();
}
void vApplicationGetIdleTaskMemory(StaticTask_t **tcb, StackType_t **stack,
                                    uint32_t *size){
 *tcb=&idle_tcb;
 *stack=idle_stack;
 *size=configMINIMAL_STACK_SIZE;
}
void vApplicationIdleHook(void){__WFI();}

void ImuRTOS_Tick(void){
 if(xTaskGetSchedulerState()!=taskSCHEDULER_NOT_STARTED) xPortSysTickHandler();
}

static void imu_task(void *arg){
 (void)arg;
 TickType_t next=xTaskGetTickCount();
 for(;;){
  MPU6050_Task();
  // Do not issue a burst of catch-up reads after a slow probe or a timeout.
  TickType_t now=xTaskGetTickCount();
  if(now-next>=pdMS_TO_TICKS(5)) next=now;
  vTaskDelayUntil(&next,pdMS_TO_TICKS(5));
 }
}
static void serial_task(void *arg){
 (void)arg;
 for(;;){
  Serial_Task();
  vTaskDelay(1);
 }
}
static void display_task(void *arg){
 (void)arg;
 for(;;){
  Battery_Task();
  vTaskDelay(1);
 }
}

void ImuRTOS_Start(void){
 if(!xTaskCreateStatic(imu_task,"imu",512,NULL,3,imu_stack,&imu_tcb) ||
    !xTaskCreateStatic(serial_task,"serial",1536,NULL,2,serial_stack,&serial_tcb) ||
    !xTaskCreateStatic(display_task,"oled",512,NULL,1,display_stack,&display_tcb))
  ImuRTOS_Fatal();
 vTaskStartScheduler();
 ImuRTOS_Fatal();
}
