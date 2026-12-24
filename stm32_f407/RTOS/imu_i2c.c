/* I2C1 is owned only by the IMU task. I2C3 is the independent OLED bus. */
#include "imu_rtos.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

extern I2C_HandleTypeDef hi2c1;
static TaskHandle_t volatile waiter;
static volatile HAL_StatusTypeDef result;
static volatile uint32_t timeouts;
static uint8_t wire[2]; // WHO_AM_I, single-byte configuration, or GYRO_ZOUT_H/L

uint32_t ImuRTOS_Timeouts(void){return timeouts;}
void I2C1_EV_IRQHandler(void){HAL_I2C_EV_IRQHandler(&hi2c1);}
void I2C1_ER_IRQHandler(void){HAL_I2C_ER_IRQHandler(&hi2c1);}

static void complete(I2C_HandleTypeDef *bus,HAL_StatusTypeDef rc){
 if(bus!=&hi2c1 || !waiter) return;
 BaseType_t switch_task=pdFALSE;
 TaskHandle_t task=waiter;
 waiter=NULL;
 result=rc;
 vTaskNotifyGiveFromISR(task,&switch_task);
 portYIELD_FROM_ISR(switch_task);
}
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *h){complete(h,HAL_OK);}
void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef *h){complete(h,HAL_OK);}
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *h){complete(h,HAL_ERROR);}

// A missing interrupt must not let a late byte or notification complete the
// next request. Disable both sources before discarding the old transfer.
static void cancel(void){
 HAL_NVIC_DisableIRQ(I2C1_EV_IRQn);
 HAL_NVIC_DisableIRQ(I2C1_ER_IRQn);
 waiter=NULL;
 __HAL_I2C_DISABLE_IT(&hi2c1,I2C_IT_EVT|I2C_IT_BUF|I2C_IT_ERR);
 __HAL_I2C_DISABLE(&hi2c1);
 HAL_StatusTypeDef status=HAL_I2C_Init(&hi2c1);
 HAL_NVIC_ClearPendingIRQ(I2C1_EV_IRQn);
 HAL_NVIC_ClearPendingIRQ(I2C1_ER_IRQn);
 if(status==HAL_OK){
  HAL_NVIC_EnableIRQ(I2C1_ER_IRQn);
  HAL_NVIC_EnableIRQ(I2C1_EV_IRQn);
 }
}

HAL_StatusTypeDef ImuRTOS_Transfer(uint16_t addr,uint8_t reg,uint8_t *buf,
                                 uint16_t size,int write){
 if(!buf || !size || size>sizeof wire) return HAL_ERROR;
 // The F4 HAL also polls BUSY on entry to the interrupt API. Check it first.
 if(__HAL_I2C_GET_FLAG(&hi2c1,I2C_FLAG_BUSY)){
  // A completion IRQ may precede release of STOP on the wire, especially
  // between consecutive register writes during startup.
  vTaskDelay(1);
  if(__HAL_I2C_GET_FLAG(&hi2c1,I2C_FLAG_BUSY)) return HAL_BUSY;
 }
 if(write) memcpy(wire,buf,size);
 (void)ulTaskNotifyTake(pdTRUE,0);
 result=HAL_ERROR;
 waiter=xTaskGetCurrentTaskHandle();
 HAL_StatusTypeDef rc=write ?
  HAL_I2C_Mem_Write_IT(&hi2c1,addr,reg,I2C_MEMADD_SIZE_8BIT,wire,size) :
  HAL_I2C_Mem_Read_IT(&hi2c1,addr,reg,I2C_MEMADD_SIZE_8BIT,wire,size);
 if(rc!=HAL_OK){
  waiter=NULL;
  return rc;
 }
 if(!ulTaskNotifyTake(pdTRUE,pdMS_TO_TICKS(4))){
  ++timeouts;
  cancel();
  return HAL_TIMEOUT;
 }
 if(result==HAL_OK && !write) memcpy(buf,wire,size);
 return result;
}
