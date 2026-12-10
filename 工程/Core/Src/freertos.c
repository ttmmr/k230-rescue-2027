/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under Ultimate Liberty license
  * SLA0044, the "License"; You may not use this file except in compliance with
  * the License. You may obtain a copy of the License at:
  *                             www.st.com/SLA0044
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "lcd_spi_154.h"
#include "fun.h"
#include "tim.h"
#include "stdio.h"
#include "IIC.h"
#include "mpu6050.h"
#include "inv_mpu.h"
#include "inv_mpu_dmp_motion_driver.h"


#include "tim.h"
#include "usart.h"
#include "gpio.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
		float pitch,roll,yaw; 		    //ŷ����
    short aacx,aacy,aacz;			//���ٶȴ�����ԭʼ����
    short gyrox,gyroy;
volatile short gyroz;		//������ԭʼ����
		float temp;
		 volatile uint8_t state;
		 uint32_t time;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
short gyro_bias;                 /* Z gyro zero bias (raw LSB), averaged at boot by GyroCal_Add() */
volatile uint8_t gyro_cal_done;              /* 1 once the boot-time gyro zero-bias calibration has finished (reported to the K230) */
volatile uint8_t imu_health;
volatile uint32_t imu_good_tick, gyro_integral;
/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .priority = (osPriority_t) osPriorityNormal,
  .stack_size = 128 * 4
};
/* Definitions for myTask02 */
osThreadId_t myTask02Handle;
const osThreadAttr_t myTask02_attributes = {
  .name = "myTask02",
  .priority = (osPriority_t) osPriorityNormal,
  .stack_size = 128 * 4
};
/* Definitions for myTask03 */
osThreadId_t myTask03Handle;
const osThreadAttr_t myTask03_attributes = {
  .name = "myTask03",
  .priority = (osPriority_t) osPriorityNormal,
  .stack_size = 128 * 4
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void StartTask02(void *argument);
void StartTask03(void *argument);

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

  /* creation of myTask02 */
  myTask02Handle = osThreadNew(StartTask02, NULL, &myTask02_attributes);

  /* creation of myTask03 */
  myTask03Handle = osThreadNew(StartTask03, NULL, &myTask03_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

#include "gyro_cal.h"

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
//��ֹС������Է��򼺷���ȫ���ĺ���
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
    short gx, gy, raw, corrected, previous = 0;
    uint32_t tick, prev_tick = 0, dt;
    TickType_t wake = xTaskGetTickCount();
    uint8_t previous_ok = 0;
    uint16_t enc[4];
    int32_t half_rem = 0;
    static GyroCal cal;
    GyroCal_Reset(&cal);
    for (;;) {
        tick = HAL_GetTick();
        if (mpu_config_ok && MPU_Get_Gyroscope(&gx, &gy, &raw) == 0) {
            dt = (uint32_t)(tick-prev_tick);
            if (!gyro_cal_done) {
                if (dt < 5 || dt > 20) GyroCal_Reset(&cal);
                enc[0] = (uint16_t)__HAL_TIM_GetCounter(&htim1);
                enc[1] = (uint16_t)__HAL_TIM_GetCounter(&htim3);
                enc[2] = (uint16_t)__HAL_TIM_GetCounter(&htim4);
                enc[3] = (uint16_t)__HAL_TIM_GetCounter(&htim8);
                if (GyroCal_Add(&cal, raw, enc, &gyro_bias)) gyro_cal_done = 1;
            }
            corrected = GyroCorrect(raw, gyro_bias);
            /* Integrated raw-rate * ms, modulo 2^32; no signed overflow. */
            if (previous_ok && dt <= 100 && gyro_cal_done)
                gyro_integral += (uint32_t)GyroStep(previous, corrected, dt, &half_rem);
            gyroz = corrected; imu_health = 1; imu_good_tick = tick;
            previous = corrected; previous_ok = gyro_cal_done;
        } else {
            if (!gyro_cal_done) GyroCal_Reset(&cal);
            imu_health = 0; gyroz = 0; previous_ok = 0;
        }
        prev_tick = tick;
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(10));
    }
}

/* USER CODE BEGIN Header_StartTask02 */
/**
* @brief Function implementing the myTask02 thread.
* @param argument: Not used
* @retval None
*/
//����2��С��ִ���˶������������
/* USER CODE END Header_StartTask02 */
void StartTask02(void *argument)
{
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        Control_Poll();
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(5));
    }
}

/* USER CODE BEGIN Header_StartTask03 */
/**
* @brief Function implementing the myTask03 thread: encoder read + 0xAA report.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask03 */
void StartTask03(void *argument)
{
  TickType_t wake = xTaskGetTickCount();
  /* USER CODE BEGIN StartTask03 */
  /* Infinite loop */
  for(;;)
  {
    Encoder_Report();   // read 4 encoders, pack 0xAA frame, send to K230
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(50));        // 20 Hz report rate
  }
  /* USER CODE END StartTask03 */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
