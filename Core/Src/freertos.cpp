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

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* ---- wheel command group ---------------------------------------------------
 * The four DDSM115 drives sit on one half-duplex RS-485 pair, so their speed
 * frames can only be sent one after the other: after each 10-byte frame
 * (0.87 ms at 115200) the bus has to stay free long enough for that drive's
 * 10-byte reply plus its turnaround.  MOTOR_REPLY_WINDOW_MS is that window.
 *
 * Group span = 3 x (window + 0.87 ms) = 8.6 ms with a 2 ms window, so the
 * slowest wheel reacts ~6.6 ms after the fastest one instead of the 30 ms the
 * old 10 ms-per-wheel loop needed.  The window after the *last* frame is the
 * one that has to come from the caller's period, so
 * SERIAL_GROUP_PERIOD_MS must stay >= group span + window (10 >= 8.6 + 2).
 * Raise the window (MOTOR_REPLY_WINDOW_MS in chassis.hpp) if the [MOT] counters
 * on USART3 show rejected frames. */
#define SERIAL_GROUP_PERIOD_MS  10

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

/* ---- motor bus diagnostics ------------------------------------------------
 * LOG() writes to USART3 (PB10/PB11) @115200, so this can be watched with a
 * plain USB-TTL adapter without touching the ROS host link or the 485 bus.
 *   rx/s = bytes per second that reached the USART2 ring.  0 means nothing is
 *          coming back from the transceiver at all: RO not wired to PA3, RE
 *          held high, A/B swapped, module is send-only, or the RX DMA died.
 *          A healthy bus reads ~10 bytes per reply x 4 drives x ~22 Hz ~ 880/s.
 *   frm/s = CRC8-Maxim valid DDSM115 feedback frames accepted per second.
 *   rej = windows that looked like a reply (id 1..4, mode 1..3) but failed CRC.
 *   rr  = times the RX DMA had to be restarted (should stay at 0).
 *   ids = one digit per motor, 1 = that drive has answered at least once. */
volatile uint32_t motRxBytes   = 0;
volatile uint32_t motRxFrames  = 0;
volatile uint32_t motRxRejects = 0;
volatile uint32_t motRxRearms  = 0;
volatile uint8_t  motRxIdMask  = 0;
static uint8_t  motRxLast[MOTOR_BYTE_SIZE] = {0};
static uint16_t motorRxSeen = 0;

/* last HAL_GetTick() seen by Feedback_Task: stays 0 if the HAL time base is dead,
 * which would silently disable every timeout and the 1 s [MOT] report below */
volatile uint32_t tickProbe = 0;

volatile uint8_t huart2Received = 0;
volatile uint32_t timerCounter = 0;

xTaskHandle Serial_Task_Handler;
xTaskHandle Sensor_Task_Handler;
xTaskHandle IMU_Task_Handler;
xTaskHandle Feedback_Task_Handler;

uint8_t motor_id[NUM_WHEEL] = {0x01, 0x02, 0x03, 0x04};
Chassis r2(motor_id, NUM_WHEEL);

extern DMA_HandleTypeDef hdma_usart2_rx;
extern DMA_HandleTypeDef hdma_usart1_rx;

/* Recover 14-byte host command frames (4-motor protocol) from the USART1 ring.
 * Frame: 0x00 | ID0 | spd0H | spd0L | ... | ID3 | spd3H | spd3L | checksum
 * Sliding window: 0x00 header + sum(b0..b12) == b13. */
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
 * at a time until a frame with id 1..4, mode 1..3 and a valid CRC8-MAXIM is found. */
static void Motor_Rx_Parse(void)
{
	uint16_t wr = (uint16_t)(MOTOR_RX_BUF - __HAL_DMA_GET_COUNTER(&hdma_usart2_rx));

	/* every byte that appeared in the ring since the last pass, whether or not
	 * it ever forms a frame: this is the "is anything coming back at all" probe */
	motRxBytes += (uint16_t)((wr - motorRxSeen) & (MOTOR_RX_BUF - 1));
	motorRxSeen = wr;

	while ((uint16_t)((wr - motorRxRead) & (MOTOR_RX_BUF - 1)) >= MOTOR_BYTE_SIZE)
	{
		uint8_t f[MOTOR_BYTE_SIZE];
		for (int k = 0; k < MOTOR_BYTE_SIZE; ++k)
		{
			f[k] = motorRxBuf[(motorRxRead + k) & (MOTOR_RX_BUF - 1)];
		}

		if (f[0] >= 0x01 && f[0] <= NUM_WHEEL && f[1] >= 1 && f[1] <= 3)
		{
			memcpy(motRxLast, f, MOTOR_BYTE_SIZE);	/* for the hex dump */

			if (r2.m_checkCRC(f))
			{
				motRxFrames++;
				motRxIdMask |= (uint8_t)(1u << (f[0] - 1));
				r2.writeBuffer((uint8_t)(f[0] - 1), f);
				motorRxRead = (uint16_t)((motorRxRead + MOTOR_BYTE_SIZE) & (MOTOR_RX_BUF - 1));
				continue;
			}
			motRxRejects++;
		}

		motorRxRead = (uint16_t)((motorRxRead + 1) & (MOTOR_RX_BUF - 1));
	}
}

/* A UART overrun, a DMA bus error or a refused re-arm leaves the ring alive but
 * silent for ever; nothing else in the firmware would ever notice. */
static void Motor_Rx_Watchdog(void)
{
	if (huart2.RxState == HAL_UART_STATE_BUSY_RX &&
	    (hdma_usart2_rx.Instance->CR & DMA_SxCR_EN) != 0u)
	{
		return;
	}

	HAL_UART_AbortReceive(&huart2);
	HAL_UART_Receive_DMA(&huart2, motorRxBuf, sizeof(motorRxBuf));
	motorRxRead = 0;			/* the old ring contents are meaningless now */
	motorRxSeen = 0;
	motRxRearms++;
}

static void Motor_Rx_Report(void)
{
	static uint32_t last = 0, lastBytes = 0, lastFrames = 0;
	uint32_t now = HAL_GetTick();

	tickProbe = now;	/* SWD-visible: stays 0 if the HAL time base is dead */

	if ((uint32_t)(now - last) < 1000u)
	{
		return;
	}
	last = now;

	uint32_t bytes  = motRxBytes  - lastBytes;	/* per second, so a dead */
	uint32_t frames = motRxFrames - lastFrames;	/* path reads 0 for ever */
	lastBytes  = motRxBytes;
	lastFrames = motRxFrames;

	LOG("[MOT] rx/s=%lu frm/s=%lu rej=%lu rr=%lu\n",
	    (unsigned long)bytes, (unsigned long)frames,
	    (unsigned long)motRxRejects, (unsigned long)motRxRearms);
	LOG("[MOT] ids=%d%d%d%d e=0x%lx s=0x%lx\n",
	    (motRxIdMask & 0x01) ? 1 : 0, (motRxIdMask & 0x02) ? 1 : 0,
	    (motRxIdMask & 0x04) ? 1 : 0, (motRxIdMask & 0x08) ? 1 : 0,
	    (unsigned long)huart2.ErrorCode, (unsigned long)huart2.RxState);
	LOG("[MOT] last=%02X%02X%02X%02X%02X%02X%02X%02X%02X%02X\n",
	    motRxLast[0], motRxLast[1], motRxLast[2], motRxLast[3], motRxLast[4],
	    motRxLast[5], motRxLast[6], motRxLast[7], motRxLast[8], motRxLast[9]);
}

/* ---- RS-485 bus discovery -------------------------------------------------
 * Answers "why is the motor bus silent?" without a scope.  Armed by the host
 * link (Chassis::HostMessageParse(): a frame whose four ID bytes are 0xEE, see
 * tools/bus_scan.py) and executed from Serial_Task, i.e. while no speed frame
 * is on the wire.  Sequence:
 *
 *   1. carrier  : ~1 s of 0x00 bytes back to back, so a multimeter on A/B
 *                 shows a steady differential - "does our driver reach the
 *                 pair at all?" becomes a voltage reading, not a scope trace.
 *   2. broadcast: {0xAA,0x64,...} stop frames.  A DDSM115 answers frames sent
 *                 to the broadcast address whatever ID it carries.
 *   3. read id  : {0xC8,0x64,...} as used by the vendor tool.
 *   4. sweep    : stop frames (speed 0) to ID 1..254, 6 ms apart.  A drive left
 *                 at a wrong/unexpected ID still answers.
 *
 * Every well formed reply is counted per ID in scanIds[] and the last one is
 * kept in scanFrame[], so the whole result can be pulled out over SWD.  All
 * frames are stop/speed 0 - the wheels cannot move during a scan. */
volatile uint8_t  scanRequest = 0;      /* host asked for a scan   */
volatile uint8_t  scanRunning = 0;      /* scan in progress        */
volatile uint32_t scanBytes   = 0;      /* bytes that came back    */
volatile uint32_t scanFrames  = 0;      /* valid DDSM115 replies   */
volatile uint8_t  scanIds[256];         /* replies counted per ID  */
volatile uint8_t  scanFrame[MOTOR_BYTE_SIZE];
static   uint16_t scanSeen = 0;

static uint8_t mot_crc8(uint8_t *f)
{
	return crc8(f, 9, CRC8_MAXIM_POLY, CRC8_MAXIM_INIT,
	            CRC8_MAXIM_REFIN, CRC8_MAXIM_REFOUT, CRC8_MAXIM_XOROUT);
}

static void Motor_Scan_Poll(void)
{
	uint16_t wr = (uint16_t)(MOTOR_RX_BUF - __HAL_DMA_GET_COUNTER(&hdma_usart2_rx));

	scanBytes += (uint16_t)((wr - scanSeen) & (MOTOR_RX_BUF - 1));
	scanSeen = wr;

	while ((uint16_t)((wr - motorRxSeen) & (MOTOR_RX_BUF - 1)) >= MOTOR_BYTE_SIZE)
	{
		uint8_t f[MOTOR_BYTE_SIZE];
		for (int k = 0; k < MOTOR_BYTE_SIZE; ++k)
		{
			f[k] = motorRxBuf[(motorRxSeen + k) & (MOTOR_RX_BUF - 1)];
		}

		if (f[1] >= 1 && f[1] <= 3 && mot_crc8(f) == f[9])
		{
			if (scanIds[f[0]] < 255) scanIds[f[0]]++;
			for (int k = 0; k < MOTOR_BYTE_SIZE; ++k) scanFrame[k] = f[k];
			scanFrames++;
			motorRxSeen = (uint16_t)((motorRxSeen + MOTOR_BYTE_SIZE) & (MOTOR_RX_BUF - 1));
			continue;
		}
		motorRxSeen = (uint16_t)((motorRxSeen + 1) & (MOTOR_RX_BUF - 1));
	}
}

/* speed 0 to <id>; 0xAA is the broadcast address of the DDSM115 */
static void Motor_Scan_Send_Stop(uint8_t id)
{
	uint8_t f[MOTOR_BYTE_SIZE] = {id, 0x64, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
	f[9] = mot_crc8(f);
	HAL_UART_Transmit(&huart2, f, MOTOR_BYTE_SIZE, 20);
}

static void Motor_Bus_Scan(void)
{
	uint8_t zeros[16] = {0};
	uint8_t rid[MOTOR_BYTE_SIZE] = {0xC8, 0x64, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

	scanRunning = 1;
	scanBytes = 0;
	scanFrames = 0;
	memset((void *)scanIds, 0, sizeof(scanIds));

	motorRxSeen = (uint16_t)(MOTOR_RX_BUF - __HAL_DMA_GET_COUNTER(&hdma_usart2_rx));
	motorRxRead = motorRxSeen;
	scanSeen    = motorRxSeen;

	/* 1. carrier - DMM on A/B should read a steady differential now.
	 * Fixed byte count (~1 s at 115200, 16 bytes per polled block) instead of a
	 * HAL_GetTick() deadline, so a stopped time base cannot hang the task. */
	for (uint32_t n = 0; n < 720u; ++n)
	{
		HAL_UART_Transmit(&huart2, zeros, sizeof(zeros), 20);
	}
	Motor_Scan_Poll();

	/* 2. broadcast stop: any drive on the bus must answer this */
	for (int n = 0; n < 10; ++n)
	{
		Motor_Scan_Send_Stop(0xAA);
		vTaskDelay(pdMS_TO_TICKS(20));
		Motor_Scan_Poll();
	}

	/* 3. vendor "read id" request */
	rid[9] = mot_crc8(rid);
	for (int n = 0; n < 5; ++n)
	{
		HAL_UART_Transmit(&huart2, rid, MOTOR_BYTE_SIZE, 20);
		vTaskDelay(pdMS_TO_TICKS(20));
		Motor_Scan_Poll();
	}

	/* 4. sweep ID 1..254 with stop frames (speed 0, harmless) */
	for (uint16_t id = 1; id <= 254; ++id)
	{
		Motor_Scan_Send_Stop((uint8_t)id);
		vTaskDelay(pdMS_TO_TICKS(6));
		Motor_Scan_Poll();
	}

	vTaskDelay(pdMS_TO_TICKS(100));	/* let the last replies land */
	Motor_Scan_Poll();

	{
		uint16_t found = 0;
		for (uint16_t id = 0; id < 256; ++id)
		{
			if (scanIds[id])
			{
				found++;
				LOG("[SCAN] id=%u replies=%u\n", (unsigned)id, (unsigned)scanIds[id]);
			}
		}
		LOG("[SCAN] done bytes=%lu frames=%lu ids=%u\n",
		    (unsigned long)scanBytes, (unsigned long)scanFrames, (unsigned)found);
	}

	/* the scan consumed the ring: resync the normal feedback reader */
	motorRxSeen = (uint16_t)(MOTOR_RX_BUF - __HAL_DMA_GET_COUNTER(&hdma_usart2_rx));
	motorRxRead = motorRxSeen;
	scanRunning = 0;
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
	/* HAL time base.  CubeMX drives the 1 ms time base from TIM6 (see
	 * stm32f4xx_hal_timebase_tim.c) and the default HAL_TIM_PeriodElapsedCallback()
	 * is what calls HAL_IncTick() for it.  Overriding this callback without
	 * incrementing the tick here leaves uwTick - and therefore HAL_GetTick() -
	 * frozen at 0 for ever, which turns every HAL timeout into a permanent
	 * wait (and silently disables all tick based diagnostics). */
	if (htim->Instance == TIM6)
	{
		HAL_IncTick();
		return;
	}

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
  xTaskCreate(IMU_Task, "IMU_Task", 256, NULL, 2, &IMU_Task_Handler);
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
	LOG("[MOT] uart2 rx dma armed s=0x%lx (0x22 = ok)\n", (unsigned long)huart2.RxState);
	/* give the drives time to finish their own power-up, then force velocity
	 * loop so they accept 0x64 speed frames */
	vTaskDelay(pdMS_TO_TICKS(200));
	r2.initMotors();
	/* Fixed 100 Hz group cadence - the rate the host publishes cmd_vel at.
	 * The old "setMotors(); vTaskDelay(5 ms)" loop actually took 45 ms per pass
	 * (4 x 10 ms inside setMotors), so the chassis applied only every fourth
	 * host frame and sampled c_velocty[] at an arbitrary phase.  vTaskDelayUntil
	 * keeps the period exactly SERIAL_GROUP_PERIOD_MS long and absorbs the
	 * jitter of the UART writes, so every host frame lands once and the four
	 * wheels are commanded from the same generation. */
	const TickType_t group_period = pdMS_TO_TICKS(SERIAL_GROUP_PERIOD_MS);
	TickType_t group_start = xTaskGetTickCount();
	while (1)
	{
		if (scanRequest)
		{
			scanRequest = 0;
			Motor_Bus_Scan();	/* diagnostic, see above */
			group_start = xTaskGetTickCount();	/* scan blocks for seconds */
		}
		r2.setMotors();
		vTaskDelayUntil(&group_start, group_period);
	}
}

void Feedback_Task(void *argument)
{
	while(1)
	{
		r2.MotorMessageSend();
		Host_Rx_Parse();	/* drain the host command ring */
		Motor_Rx_Watchdog();	/* restart the motor RX DMA if it ever died */
		Motor_Rx_Parse();	/* drain the motor feedback ring */
		Motor_Rx_Report();	/* USART3 @115200: one diagnostic line per second */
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

