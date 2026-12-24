#pragma once
#include <stdint.h>
void Encoder_Init(void);
int32_t Encoder_Raw(unsigned i);
uint32_t Encoder_M1Pulses(void); // unsigned TIM2 edges at latest sample
float Encoder_Sample(float rpm[3],int32_t delta[3]);
