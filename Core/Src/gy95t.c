/*
 * gy95t.c
 *
 *  Created on: Oct 19, 2024
 *      Author: chengty
 */
#include "gy95t.h"
#include "usart.h"

void iic_read(uint8_t add, uint8_t *data, uint8_t len)
{
    HAL_StatusTypeDef ret;

    ret = HAL_I2C_Master_Transmit(&hi2c1, (uint16_t)iic_add << 1, &add, 1, 100);
    if (ret != HAL_OK) {
        LOG("I2C: TX fail\r\n");   /* debug UART only - never the host link (USART1) */
        return;
    }

    ret = HAL_I2C_Master_Receive(&hi2c1, (uint16_t)iic_add << 1, data, len, 100);
    if (ret != HAL_OK) {
        LOG("I2C: RX fail\r\n");
    }
}

uint8_t gy95_Init(uint8_t *data)
{
    HAL_StatusTypeDef ret;
    uint8_t who = 0;
    uint8_t reg = 0x02;             /* device-id register */

    ret = HAL_I2C_Master_Transmit(&hi2c1, (uint16_t)iic_add << 1, &reg, 1, 200);
    if (ret != HAL_OK) {
        return 0;                   /* IMU is not answering yet */
    }

    ret = HAL_I2C_Master_Receive(&hi2c1, (uint16_t)iic_add << 1, &who, 1, 100);
    if (ret != HAL_OK) {
        return 0;
    }

    if (data != NULL) {
        *data = who;
    }
    return 1;                       /* device answered on the bus */
}


void gy95_All(gy* my_95Q)
{
	uint8_t data_L = 0;
    uint8_t data_H = 0;

    iic_read(ACC_X_L, &data_L, 1);
    iic_read(ACC_X_H, &data_H, 1);
    my_95Q->Acc_x = (int16_t)((data_H << 8) | data_L);

    iic_read(ACC_Y_L, &data_L, 1);
    iic_read(ACC_Y_H, &data_H, 1);
    my_95Q->Acc_y = (int16_t)((data_H << 8) | data_L);

    iic_read(ACC_Z_L, &data_L, 1);
    iic_read(ACC_Z_H, &data_H, 1);
    my_95Q->Acc_z = (int16_t)((data_H << 8) | data_L);

    iic_read(GYRO_X_L, &data_L, 1);
    iic_read(GYRO_X_H, &data_H, 1);
    my_95Q->Gyro_x = (int16_t)((data_H << 8) | data_L);

    iic_read(GYRO_Y_L, &data_L, 1);
    iic_read(GYRO_Y_H, &data_H, 1);
    my_95Q->Gyro_y = (int16_t)((data_H << 8) | data_L);

    iic_read(GYRO_Z_L, &data_L, 1);
    iic_read(GYRO_Z_H, &data_H, 1);
    my_95Q->Gyro_z = (int16_t)((data_H << 8) | data_L);

    iic_read(Q0_L, &data_L, 1);
    iic_read(Q0_H, &data_H, 1);
    my_95Q->Q0 = (int16_t)((data_H << 8) | data_L) / 1000;

    iic_read(Q1_L, &data_L, 1);
	iic_read(Q1_H, &data_H, 1);
	my_95Q->Q1 = (int16_t)((data_H << 8) | data_L) / 1000;

	iic_read(Q2_L, &data_L, 1);
	iic_read(Q2_H, &data_H, 1);
	my_95Q->Q2 = (int16_t)((data_H << 8) | data_L) / 1000;

	iic_read(Q3_L, &data_L, 1);
	iic_read(Q3_H, &data_H, 1);
	my_95Q->Q3 = (int16_t)((data_H << 8) | data_L) / 1000;
}
