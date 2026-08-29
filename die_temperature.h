#ifndef DIE_TEMPERATURE_H
#define DIE_TEMPERATURE_H

#include <stdint.h>

void DieTemperature_Init(void);
int16_t DieTemperature_ReadTenthDegreeC(void);
int16_t DieTemperature_GetLatestTenthDegreeC(void);

#endif
