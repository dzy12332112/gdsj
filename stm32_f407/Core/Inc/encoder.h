#pragma once
#include <stdint.h>
void Encoder_Init(void);
int32_t Encoder_Raw(unsigned i);
float Encoder_Sample(float rpm[3],int32_t delta[3]);
