/* host-test stub of Core/Inc/gy95t.h (drops the i2c/register includes) */
#ifndef FW_STUB_GY95T_H
#define FW_STUB_GY95T_H
#include <stdint.h>

typedef struct
{
	int16_t Acc_x, Acc_y, Acc_z;
	int16_t Gyro_x, Gyro_y, Gyro_z;
	int16_t Q0, Q1, Q2, Q3;
} gy;

uint8_t gy95_Init(uint8_t mode);
void    gy95_All(gy *out);
#endif
