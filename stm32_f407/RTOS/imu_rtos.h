#pragma once
#include "main.h"

void ImuRTOS_Start(void);
void ImuRTOS_Tick(void);
HAL_StatusTypeDef ImuRTOS_Transfer(uint16_t addr, uint8_t reg, uint8_t *buf,
                                 uint16_t size, int write);
uint32_t ImuRTOS_Timeouts(void);
