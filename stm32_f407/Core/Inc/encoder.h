#pragma once
#include <stdint.h>
void Encoder_Init(void);
int32_t Encoder_Raw(unsigned i);
uint32_t Encoder_M1Pulses(void); // unsigned TIM8 CH2 edges at latest sample
uint32_t Encoder_M2Pulses(void); // unsigned TIM3 CH2 rising edges
uint32_t Encoder_M2DirectionEdges(void); // PA6 EXTI events, both polarities
float Encoder_Sample(float rpm[3],int32_t delta[3]);
