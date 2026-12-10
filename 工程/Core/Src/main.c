/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
#include "main.h"
#include "cmsis_os.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "lcd_spi_154.h"
#include "fun.h"

#include "stdio.h"
#include "IIC.h"
#include "mpu6050.h"
#include "inv_mpu.h"
#include "inv_mpu_dmp_motion_driver.h"


/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
double P=0.40;
double I=0.05;
double D=0.01; 
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
uint8_t redata;
extern volatile uint8_t state;
extern int16_t set_speed;

#include "rescue_protocol.h"
static RescueParser control_parser;
static volatile RescueCommand control_cmd = {0, '4', '7', 'b', 300};
static volatile uint32_t control_received;
static volatile uint8_t control_seen;
volatile uint8_t control_ack, control_motion = '4', control_claw = '7', control_camera = 'b';
volatile uint8_t control_expired = 1, uart_error_count;
volatile uint8_t mpu_config_ok;
uint8_t rx_trace[64], rx_trace_idx;

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    RescueCommand packet;
    if (huart->Instance != USART1) return;
    rx_trace[rx_trace_idx++ & 63] = redata;
    if (Rescue_Parse(&control_parser, redata, &packet)) {
        /* Duplicates must not extend a motion lease. */
        if (!control_seen || packet.seq != control_cmd.seq) {
            control_cmd = packet;
            control_received = HAL_GetTick();
            control_seen = 1;
        }
    }
    HAL_UART_Receive_IT(huart, &redata, 1);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART1) return;
    uart_error_count++;
    control_parser.used = 0;
    control_seen = 0; /* next control tick stops; require a new valid frame */
    __HAL_UART_CLEAR_OREFLAG(huart);
    HAL_UART_Receive_IT(huart, &redata, 1);
}

/* Called every 5 ms, independently of the K230 camera / inference loop. */
void Control_Poll(void)
{
    RescueCommand cmd;
    uint32_t received, now, key;
    uint8_t seen, motion;
    key = __get_PRIMASK(); __disable_irq();
    cmd = control_cmd; received = control_received; seen = control_seen;
    __set_PRIMASK(key);
    IWDG->KR = 0xAAAA; /* control task heartbeat; independent hardware watchdog */
    now = HAL_GetTick();
    control_expired = (!seen || (uint32_t)(now-received) >= cmd.ttl);
    motion = cmd.motion;
    if (control_expired || !imu_health || !gyro_cal_done ||
        (uint32_t)(now-imu_good_tick) > 100) motion = '4';
    /* Servo targets are applied atomically with a valid command. */
    if (seen && !control_expired) {
        __HAL_TIM_SetCompare(&htim9, TIM_CHANNEL_2, cmd.claw == '6' ? 1000 : 1600);
        __HAL_TIM_SetCompare(&htim9, TIM_CHANNEL_1, cmd.camera == 'c' ? 1520 : 1050);
        control_claw = cmd.claw; control_camera = cmd.camera; control_ack = cmd.seq;
    }
    if (motion == control_motion) return;
    switch (motion) {
        case '1': car_go(); break;
        case '2': Turn_left(); break;
        case '3': Turn_right(); break;
        case '5': back(); break;
        case '8': car_go_slow(); break;
        case '9': Turn_left_slow(); break;
        case '0': Turn_right_slow(); break;
        default: stop(); break;
    }
    control_motion = motion;
}
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void MX_FREERTOS_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */
	
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM2_Init();
  MX_USART1_UART_Init();
  MX_TIM9_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM8_Init();
  /* USER CODE BEGIN 2 */
	
    /* Raw gyro is the sole attitude source. Do not start an unused DMP/FIFO. */
    mpu_config_ok = (MPU_Init() == 0);

		
	//���PWM�źų�ʼ��
	HAL_TIM_PWM_Start(&htim2,TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim2,TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim2,TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim2,TIM_CHANNEL_4);
	
	
	//��������ͷ�Ƕȶ��
	HAL_TIM_PWM_Start(&htim9,TIM_CHANNEL_1);
	
	//����צ�ӵĶ��PWM����
	HAL_TIM_PWM_Start(&htim9,TIM_CHANNEL_2);
	
	//����ͷ��ʼλ�á���̧��
	/* Camera start angle: on this car CCR 1050 is the normal raised view and 1520 looks down (verified 2026-12-08). */
	__HAL_TIM_SetCompare(&htim9,TIM_CHANNEL_1,1050);
	
	//���ڳ�ʼ��
	HAL_UART_Receive_IT(&huart1,&redata,1);
	
	//�������������ʼ��(TIM1/TIM3/TIM4/TIM8)������ӦM1/M2/M3/M4
	HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);
	HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
	HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
	HAL_TIM_Encoder_Start(&htim8, TIM_CHANNEL_ALL);
	

	//��ʱ��PID��ʼ��
	//HAL_TIM_Base_Start_IT(&htim14);
	
	//����צ�ӵĶ����ʼʱ�ر�
	Servo_SetAngle2(100);
	
	//	while(HAL_GPIO_ReadPin(GPIOE,GPIO_PIN_13)==SET);					//�ܿ��أ�K230��STM32�Ŀ��ش򿪺��ٴ��ܿ���С����������
  /* USER CODE END 2 */

  /* About 2 seconds with nominal 32kHz LSI; serviced only by Control_Poll.
     Freeze under debugger halt to permit deliberate debugging/flashing. */
  DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_IWDG_STOP;
  IWDG->KR = 0x5555;
  IWDG->PR = 6;
  IWDG->RLR = 249;
  IWDG->KR = 0xCCCC;
  IWDG->KR = 0xAAAA;

  /* Init scheduler */
  osKernelInitialize();  /* Call init function for freertos objects (in freertos.c) */
  MX_FREERTOS_Init();
  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */
  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 80;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */


  /* USER CODE END Callback 1 */

/* USER CODE END 4 */

 /**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM5 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM5) {
    HAL_IncTick();
  }
	//�жϻص�����������ִ�ж�ʱ���жϳ���
  /* USER CODE BEGIN Callback 1 */
	if (htim->Instance == TIM14) {
    
		
	
		
  }
  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
