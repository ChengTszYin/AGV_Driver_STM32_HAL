/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include <chassis.hpp>
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdint.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
#define receiveByteSize 20
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
uint8_t receiveBytes[receiveByteSize];

/* ---- host command ring: USART1 RX runs in DMA circular mode ----
 * The old normal-mode DMA could only be re-armed from the RxCplt callback, and
 * a single overrun left RxState=BUSY_RX so the re-arm was silently refused and
 * the host link died for ever. */
#define HOST_RX_BUF 256
uint8_t hostRxBuf[HOST_RX_BUF];
static uint16_t hostRxRead = 0;

/* DDSM115 feedback: USART2 RX runs in DMA circular mode, so the stream is a
 * free running ring (host echo + motor replies).  Frames are recovered by a
 * sliding-window search instead of assuming 10-byte alignment. */
#define MOTOR_RX_BUF 512
uint8_t motorRxBuf[MOTOR_RX_BUF];
static uint16_t motorRxRead = 0;

volatile uint8_t huart2Received = 0;
volatile uint32_t timerCounter = 0;

xTaskHandle Serial_Task_Handler;
xTaskHandle Sensor_Task_Handler;
xTaskHandle IMU_Task_Handler;
xTaskHandle Feedback_Task_Handler;

uint8_t motor_id[6] = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06};
Chassis r2(motor_id, 6);

extern DMA_HandleTypeDef hdma_usart2_rx;
extern DMA_HandleTypeDef hdma_usart1_rx;

/* Recover 20-byte host command frames from the USART1 ring.
 * Sliding window: 0x00 header + sum(b0..b18) == b19. */
static void Host_Rx_Parse(void)
{
	uint16_t wr = (uint16_t)(HOST_RX_BUF - __HAL_DMA_GET_COUNTER(&hdma_usart1_rx));

	while ((uint16_t)((wr - hostRxRead) & (HOST_RX_BUF - 1)) >= receiveByteSize)
	{
		uint8_t f[receiveByteSize];
		for (uint8_t k = 0; k < receiveByteSize; ++k)
		{
			f[k] = hostRxBuf[(hostRxRead + k) & (HOST_RX_BUF - 1)];
		}

		uint8_t sum = 0;
		for (uint8_t k = 0; k < receiveByteSize - 1; ++k) sum += f[k];

		if (f[0] == 0x00 && sum == f[receiveByteSize - 1])
		{
			r2.HostMessageParse(f);
			hostRxRead = (uint16_t)((hostRxRead + receiveByteSize) & (HOST_RX_BUF - 1));
		}
		else
		{
			hostRxRead = (uint16_t)((hostRxRead + 1) & (HOST_RX_BUF - 1));
		}
	}
}

/* Recover DDSM115 feedback from the free-running USART2 ring.
 * The stream is host echo + motor replies in arbitrary phase, so slide one byte
 * at a time until a frame with id 1..6, mode 1..3 and a valid CRC8-MAXIM is found. */
static void Motor_Rx_Parse(void)
{
	uint16_t wr = (uint16_t)(MOTOR_RX_BUF - __HAL_DMA_GET_COUNTER(&hdma_usart2_rx));

	while ((uint16_t)((wr - motorRxRead) & (MOTOR_RX_BUF - 1)) >= MOTOR_BYTE_SIZE)
	{
		uint8_t f[MOTOR_BYTE_SIZE];
		for (int k = 0; k < MOTOR_BYTE_SIZE; ++k)
		{
			f[k] = motorRxBuf[(motorRxRead + k) & (MOTOR_RX_BUF - 1)];
		}

		if (f[0] >= 0x01 && f[0] <= NUM_WHEEL && f[1] >= 1 && f[1] <= 3 &&
		    r2.m_checkCRC(f))
		{
			r2.writeBuffer((uint8_t)(f[0] - 1), f);
			motorRxRead = (uint16_t)((motorRxRead + MOTOR_BYTE_SIZE) & (MOTOR_RX_BUF - 1));
		}
		else
		{
			motorRxRead = (uint16_t)((motorRxRead + 1) & (MOTOR_RX_BUF - 1));
		}
	}
}
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	if (huart == &huart1)
	{
		/* circular DMA keeps running, the ring is parsed by Host_Rx_Parse() */
	}

	if (huart == &huart2)
	{
		huart2Received = 1;
		timerCounter = 0;
		/* nothing to do: circular DMA keeps running, the ring is parsed by
		 * Motor_Rx_Parse() from Serial_Task */
	}
}

/* Any framing/overrun/noise error aborts the DMA reception inside the HAL and
 * leaves the handle alive but not receiving - re-arm it here, otherwise the
 * motor bus (and the host link) stays deaf for ever. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	if (huart == &huart2)
	{
		HAL_UART_Receive_DMA(&huart2, motorRxBuf, sizeof(motorRxBuf));
	}
	else if (huart == &huart1)
	{
		HAL_UART_Receive_DMA(&huart1, hostRxBuf, sizeof(hostRxBuf));
	}
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	if (htim == &htim4)
	{
		if (huart2Received)
		{
			huart2Received = 0; // Reset the flag
			timerCounter = 0;	// Reset the timer counter
		}
		else
		{
			timerCounter++;
			if (timerCounter >= 2) // Adjust the value based on your timer period (e.g., 2 for 1 second if the timer period is 0.5 seconds)
			{
				timerCounter = 1;
			}
		}
	}
}
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

void Serial_Task(void *argument);
void Sensor_Task(void *argument);
void IMU_Task(void *argument);
void Feedback_Task(void *argument);
/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  xTaskCreate(Serial_Task, "Serial_Task_", 256, NULL, 5, &Serial_Task_Handler);
  xTaskCreate(Sensor_Task, "Sensor_Task", 128, NULL, 4, &Sensor_Task_Handler);
  xTaskCreate(Feedback_Task, "Feedback_Task", 256, NULL, 3, &Feedback_Task_Handler);
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
void Serial_Task(void *argument)
{
	HAL_TIM_Base_Start_IT(&htim4);
	HAL_UART_Receive_DMA(&huart1, hostRxBuf, sizeof(hostRxBuf));	/* circular */
	HAL_UART_Receive_DMA(&huart2, motorRxBuf, sizeof(motorRxBuf));	/* circular */
	while (1)
	{
		r2.setMotors();
		vTaskDelay(pdMS_TO_TICKS(5));
	}
}

void Feedback_Task(void *argument)
{
	while(1)
	{
		r2.MotorMessageSend();
		Host_Rx_Parse();	/* drain the host command ring */
		Motor_Rx_Parse();	/* drain the motor feedback ring */
	}

}

void Sensor_Task(void *argument)
{
	HAL_TIM_Base_Start(&htim2);
	HAL_TIM_IC_Start_IT(&htim2,TIM_CHANNEL_1);
	HAL_TIM_Base_Start(&htim3);
	HAL_TIM_IC_Start_IT(&htim3,TIM_CHANNEL_1);
	while (1)
	{
		r2.run_sensors();
	}
}

void IMU_Task(void *argument)
{
	r2.run_imu();
}
/* USER CODE END Application */

