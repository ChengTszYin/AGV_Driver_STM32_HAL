/*
 * chassis.cpp
 *
 *  Created on: May 17, 2026
 *      Author: user
 */

#include <chassis.hpp>

/* bus discovery diagnostic, defined in freertos.cpp */
extern volatile uint8_t scanRequest;

Chassis::Chassis(uint8_t* _id, int num_motor)
{
	if (num_motor > NUM_WHEEL)
	{
		num_motor = NUM_WHEEL;	// never index past the fixed-size arrays
	}
	/* every slot gets a defined value: setMotors(), m_checkCRC() and
	 * MotorMessageSend() all walk NUM_WHEEL entries */
	for (int i = 0; i < NUM_WHEEL; ++i)
	{
		if (i < num_motor)
		{
			m_id[i] = (_id != nullptr) ? _id[i] : (uint8_t)(0x01 + i);
			motor[i] = new DDSM115(m_id[i]);
		}
		else
		{
			m_id[i] = 0;
			motor[i] = nullptr;
		}
		c_velocty[i] = 0;
		m_velocty[i] = 0;
	}
};

void Chassis::initMotors()
{
	/* A DDSM115 does not guarantee a control mode after power-up, and a drive
	 * that sits in position mode silently ignores every 0x64 speed frame.  Force
	 * velocity loop once at start-up, 10 ms apart so each drive gets the
	 * half-duplex bus to itself.  Two passes: a drive that is still booting
	 * drops the first frame without complaint. */
	for (uint8_t pass = 0; pass < 2; ++pass)
	{
		for (uint8_t i = 0; i < NUM_WHEEL; ++i)
		{
			if (motor[i] == nullptr)
			{
				continue;
			}
			motor[i]->setMode(VELOCITY_LOOP);
			vTaskDelay(pdMS_TO_TICKS(10));
		}
	}
}

uint8_t Chassis::checksum(uint8_t *data, uint8_t len)
{
	uint8_t crc = 0;
	for (uint8_t i = 0; i < len - 1; i++)
	{
		crc += data[i];
	}
	return crc;
};

uint8_t Chassis::m_checkCRC(uint8_t* bufferByte)
{
	uint8_t _data[MOTOR_BYTE_SIZE];
	memcpy(_data, bufferByte, MOTOR_BYTE_SIZE);
	for(uint8_t i = 0; i < NUM_WHEEL; i++)
	{
		if(_data[0] == m_id[i])
		{
			return motor[i]->checkCRC(_data);
		}

	}
	return 0;
}

void Chassis::HostMessageParse(uint8_t *receiveBytes)
{
    uint8_t data[receiveByteSize];
    memcpy(data, receiveBytes, receiveByteSize);

    // CRC check: sum of all bytes before the checksum must equal the last byte
    uint8_t computed_crc = 0;
    for (uint8_t i = 0; i < receiveByteSize - 1; i++) {
        computed_crc += data[i];
    }

    if (data[0] == 0x00 && computed_crc == data[receiveByteSize - 1])   // valid header + CRC
    {
        /* Speeds are mapped by slot: motor[i] already carries the ID it was
         * built with (a DDSM115 keeps its ID in flash and never takes it from
         * the bus), so the ID bytes sent by the host are informational only.
         * Overwriting m_id[] here used to let one bad frame - the host CRC is a
         * plain 8 bit sum - break m_checkCRC() feedback matching for ever. */
        /* Written under a critical section: setMotors() snapshots the whole
         * array in Serial_Task, and a half-written group (two wheels new, two
         * old) is what made the wheels run out of step. */
        int16_t spd0 = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
        int16_t spd1 = (int16_t)(((uint16_t)data[5] << 8) | data[6]);
        int16_t spd2 = (int16_t)(((uint16_t)data[8] << 8) | data[9]);
        int16_t spd3 = (int16_t)(((uint16_t)data[11] << 8) | data[12]);
        taskENTER_CRITICAL();
        c_velocty[0] = spd0;
        c_velocty[1] = spd1;
        c_velocty[2] = spd2;
        c_velocty[3] = spd3;
        taskEXIT_CRITICAL();

        /* Diagnostic trigger: the ID bytes are informational only for this
         * firmware, so 0xEE in all four of them arms the RS-485 bus discovery
         * (Motor_Bus_Scan() in freertos.cpp).  The ROS node always sends the
         * real drive IDs (1..4), so this can never fire by accident. */
        if (data[1] == 0xEE && data[4] == 0xEE && data[7] == 0xEE && data[10] == 0xEE)
        {
            scanRequest = 1;
        }
    }
    else
    {
        taskENTER_CRITICAL();
        memset(c_velocty, 0, sizeof(c_velocty));
        taskEXIT_CRITICAL();
    }

//    LOG("Cmd Vel: %d %d %d %d %d %d \n", c_velocty[0], c_velocty[1], c_velocty[2], c_velocty[3], c_velocty[4], c_velocty[5]);
}

void Chassis::MotorMessageSend()
{
	uint32_t tick_delay = pdMS_TO_TICKS(10);
	uint8_t sendData[42] = {0};
	sendData[0] = 0xAA;
	sendData[1] = m_id[0] ;
	sendData[2] = (m_velocty[0] >> 8) & 0xFF;
	sendData[3] = m_velocty[0] & 0xFF;
	sendData[4] = m_id[1];
	sendData[5] = (m_velocty[1] >> 8) & 0xFF;
	sendData[6] = m_velocty[1] & 0xFF;
	sendData[7] = m_id[2];
	sendData[8] = (m_velocty[2] >> 8) & 0xFF;
	sendData[9] = m_velocty[2] & 0xFF;
	sendData[10] = m_id[3];
	sendData[11] = (m_velocty[3] >> 8) & 0xFF;
	sendData[12] = m_velocty[3] & 0xFF;
	sendData[13] = (my_95Q.Acc_x >> 8) & 0xFF;
	sendData[14] = my_95Q.Acc_x & 0XFF;
	sendData[15] = (my_95Q.Acc_y >> 8) & 0xFF;
	sendData[16] = my_95Q.Acc_y & 0xFF;
	sendData[17] = (my_95Q.Acc_z >> 8) & 0xFF;
	sendData[18] = my_95Q.Acc_z & 0xFF;
	sendData[19] = (my_95Q.Gyro_x >> 8) & 0XFF;
	sendData[20] = my_95Q.Gyro_x & 0xFF;
	sendData[21] = (my_95Q.Gyro_y >> 8) & 0xFF;
	sendData[22] = my_95Q.Gyro_y & 0xFF;
	sendData[23] = (my_95Q.Gyro_z >> 8) & 0xFF;
	sendData[24] = my_95Q.Gyro_z & 0xFF;
	sendData[25] = (my_95Q.Q0 >> 8) & 0xFF;
	sendData[26] = my_95Q.Q0 & 0xFF;
	sendData[27] = (my_95Q.Q1 >> 8) & 0xFF;
	sendData[28] = my_95Q.Q1 & 0xFF;
	sendData[29] = (my_95Q.Q2 >> 8) & 0xFF;
	sendData[30] = my_95Q.Q2 & 0xFF;
	sendData[31] = (my_95Q.Q3 >> 8) & 0xFF;
	sendData[32] = my_95Q.Q3 & 0xFF;
	sendData[33] = (distance1 >> 8) & 0xFF;
	sendData[34] = (distance1) & 0xFF;
	sendData[35] = (distance2 >> 8) & 0xFF;
	sendData[36] = (distance2) & 0xFF;
	sendData[37] = d80nk_[0] & 0xFF;
	sendData[38] = d80nk_[1] & 0xFF;
	sendData[39] = d80nk_[2] & 0xFF;
	sendData[40] = d80nk_[3] & 0xFF;
	sendData[41] = checksum(sendData, 42);
	HAL_UART_Transmit(&huart1, sendData, 42, HAL_MAX_DELAY);
	vTaskDelay(tick_delay);
};

void Chassis::setMotors()
{
	/* ---- 1. one atomic snapshot per group --------------------------------
	 * HostMessageParse() runs in Feedback_Task and writes c_velocty[] while this
	 * loop walks it in Serial_Task.  Reading it wheel by wheel let a newer host
	 * frame land between wheel 1 and wheel 3, so half the group ran the new
	 * target and half kept the old one: on every speed change two wheels were a
	 * whole command period behind the other two, which is exactly what "some
	 * motors lag behind the others" looks like.  Latch all four first, then
	 * command nothing but that generation. */
	int16_t spd[NUM_WHEEL];
	taskENTER_CRITICAL();
	for (uint8_t i = 0; i < NUM_WHEEL; ++i)
	{
		spd[i] = c_velocty[i];
	}
	taskEXIT_CRITICAL();

	/* ---- 2. one tight burst, reply window between frames -----------------
	 * The old loop spent 10 ms per wheel, so the group was spread over 40 ms
	 * and wheel 0 reacted 30 ms before wheel 3 - 15 mm at 0.5 m/s, on every
	 * start, stop and direction change.  The bus only needs
	 * MOTOR_REPLY_WINDOW_MS between frames, which puts the whole group on the
	 * wire in ~8.6 ms.  No window after the last wheel: the caller's period
	 * provides it (see SERIAL_GROUP_PERIOD_MS in freertos.cpp). */
	for (uint8_t i = 0; i < NUM_WHEEL; ++i)
	{
		if (motor[i] == nullptr)
		{
			continue;
		}
		motor[i]->setVelocity(spd[i], 0);
		if (i + 1 < NUM_WHEEL)
		{
			vTaskDelay(pdMS_TO_TICKS(MOTOR_REPLY_WINDOW_MS));
		}
	}
};


void Chassis::writeBuffer(uint8_t id, uint8_t* responseBuffer)
{
    if (id >= NUM_WHEEL || motor[id] == nullptr || responseBuffer == nullptr) {
         LOG("ERROR: bad id %d\n", id);   // you can keep for debug
        return;
    }

    uint8_t buffers[10];
    memcpy(buffers, responseBuffer, 10);

    motor[id]->parse_buffer_DMA(buffers, 0);
    int16_t vel = motor[id]->velocity;
    if (vel > 32767) {
		vel = vel - 65536;
	}
    m_velocty[id] = vel;

//    LOG("m_velocty[%d]: %d\n", id, m_velocty[id]);
}

const short* Chassis::get_C_Velocity() const
{
    return c_velocty;
}

void Chassis::d80nk_read()
{
	GPIO_PinState pinStates[NUM_PROX];
	pinStates[0] = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15);
	pinStates[1] = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_14);
	pinStates[2] = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_13);
	pinStates[3] = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_12);
	for (int i = 0; i < 4; i++)
	{
		if (pinStates[i] == GPIO_PIN_SET)
		{
			d80nk_[i] = '0';
		}
		else
		{
			d80nk_[i] = '1';
			//			sprintf(message,"Sensor ON\n");
			//			HAL_UART_Transmit(&huart3, message, sizeof(message), HAL_MAX_DELAY);
		}
	}
};

void Chassis::run_sensors()
{
	uint32_t send_delay = pdMS_TO_TICKS(100);
	distance1 = HCSR04_Read_l();
	distance2 = HCSR04_Read_r();
	d80nk_read();
	vTaskDelay(send_delay);
};

void Chassis::run_imu()
{
	uint32_t tick_delay = pdMS_TO_TICKS(200);
	uint8_t inited = 0;
	do {
		inited = gy95_Init(0);
		LOG("IMU not inited\n");
		vTaskDelay(tick_delay);
	} while (inited != 1);
	while(1)
	{
		LOG("IMU is inited\n");
		gy95_All(&my_95Q);
		vTaskDelay(tick_delay);
	}
};
