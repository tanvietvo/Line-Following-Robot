/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define PULSES_PER_ENCODER_REV     11.0f
#define ENCODER_REVS_PER_MOTOR_REV 168.0f

#define MAX_PWM                    100.0f
#define MIN_PWM                    0.0f
//#define MAX_SPEED RAD_PER_REV
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
#define PULSES_PER_MOTOR_REV (PULSES_PER_ENCODER_REV * ENCODER_REVS_PER_MOTOR_REV * 4.0f)
#define RAD_PER_REV (2.0f * 3.14159265f)
#define MAX_SPEED   (2.0f * 3.14159265f)
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
uint8_t rxBuffer[100];           // buffer chứa chuỗi
uint8_t rxByte;
uint8_t rxIndex = 0;
uint8_t isCompleteData;

uint32_t lastEncoder = 0;
float motorSpeed = 0.0f;
float encoderSpeed = 0.0f;
uint32_t lastEn = 0;

uint32_t lastTick = 0;

uint32_t currentPWM = 0;
uint32_t targetPWM = 0;

int8_t direction = 0;

DataHandle* data = NULL;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
void Motor_ReadEncoder();
void Motor_UpdatePWM();
void Motor_Operate();
void Slave_ReadCommand(char*);
char* ParseModeString(Mode);
void Motor_GetDirection();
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
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  char readyMsg[] = "The left wheel is ready...\r\n";
  HAL_UART_Transmit(&huart2, (uint8_t*)readyMsg, strlen(readyMsg), HAL_MAX_DELAY);
  HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  HAL_UART_Receive_IT(&huart2, &rxByte, 1);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	if (data != NULL)
	{
		if (isCompleteData)
		{
			printf("rxByte = %c, rxIndex = %d\r\n", rxByte, rxIndex);
			Motor_Operate();

			isCompleteData = 0;
		}

		if (data->mode != Braking && data->mode != Floating)
		{
			if (HAL_GetTick() - lastTick >= 100)
			{
				Motor_ReadEncoder();
				Motor_UpdatePWM();

				lastTick = HAL_GetTick();
			}
		}
	}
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 83;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 99;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim4, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7|GPIO_PIN_8, GPIO_PIN_RESET);

  /*Configure GPIO pins : PA7 PA8 */
  GPIO_InitStruct.Pin = GPIO_PIN_7|GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	if (huart->Instance == USART2)
	{
		if (rxByte != '\r' && rxIndex < sizeof(rxBuffer) - 1)	//chỉ check hoặc \r hoặc \n
		{
			rxBuffer[rxIndex++] = rxByte;
		}
		else
		{
			rxBuffer[rxIndex] = '\0';
			Slave_ReadCommand((char*)rxBuffer);
			isCompleteData = 1;
			rxIndex = 0;
		}

		//Nhận 1 byte tiếp theo
		HAL_UART_Receive_IT(&huart2, &rxByte, 1);
	}
}

void Motor_ReadEncoder()
{
	int32_t currentEncoder = __HAL_TIM_GET_COUNTER(&htim4);
	int16_t delta = (int16_t)(currentEncoder - lastEncoder);	//Encoder pulses/100ms

	float deltaPerSec = delta * 10.0f;
	float motorRevPerSec = deltaPerSec / (PULSES_PER_MOTOR_REV);

	motorSpeed = fabs(motorRevPerSec * (RAD_PER_REV));
	encoderSpeed = fabs(deltaPerSec * (RAD_PER_REV));

	lastEncoder = currentEncoder;

	char buffer[50];
	snprintf(buffer, sizeof(buffer), "Left motor: %.2f rad/s \r", motorSpeed);
	HAL_UART_Transmit(&huart2, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);
}

uint32_t Motor_PWM_CalculatePI()
{
	float ki = 4.0f;
	float kp = 1.5f;
	static float ei = 0.0f;

	float error = data->speed - motorSpeed;
	ei += error;

	if (ei > 100.0f) ei = 100.0f;
	if (ei < -100.0f) ei = -100.0f;

	float pwm = kp * error + ki * ei;

	if (pwm > MAX_PWM)
		return MAX_PWM;
	if (pwm < MIN_PWM)
		return MIN_PWM;
	return (uint32_t)pwm;

//	// PI hệ số
//	const float kp = 3.0f;
//	const float ki = 1.0f;
//
//	// Giới hạn tích phân để chống bão hòa
//	const float ei_max = 1000.0f;
//	const float ei_min = -1000.0f;
//
//	// Giới hạn PWM đầu ra (tính theo %)
//	const float pwm_max = 100.0f;
//	const float pwm_min = 0.0f;
//
//	static float ei = 0;  // Tích phân lỗi
//
//	float dt = 0.1f;
//
//	float error = data->speed - realSpeed;
//
//	// Tích phân lỗi có tính thời gian (nếu dt > 0)
//	ei += error * dt;
//
//	// Giới hạn tích phân
//	if (ei > ei_max) ei = ei_max;
//	if (ei < ei_min) ei = ei_min;
//
//	// Tính PWM đầu ra
//	float output = kp * error + ki * ei;
//
//	// Giới hạn đầu ra PWM
//	if (output > pwm_max) output = pwm_max;
//	if (output < pwm_min) output = pwm_min;
//
//	return output;
}

void Motor_UpdatePWM()
{
	targetPWM = Motor_PWM_CalculatePI();

	if (currentPWM < targetPWM)
		currentPWM += 1;
	else if (currentPWM > targetPWM)
		currentPWM -= 1;

	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, targetPWM);
}

void Slave_ReadCommand(char* input)
{
	if (data != NULL)
	{
		free(data);
		data = NULL;
	}

	data = malloc(sizeof(DataHandle));
	if (data == NULL)
	{
		char memoryAllocErr[] = "Memory of DataHandle is not allocated\r";
		HAL_UART_Transmit(&huart2, (uint8_t*)memoryAllocErr, strlen(memoryAllocErr), HAL_MAX_DELAY);
		return;
	}

	int mode;
	float speed;

	if (sscanf(input, "%d,%f", &mode, &speed) == 2)
	{
		data->mode = (Mode)mode;
		data->speed = speed > MAX_SPEED ? MAX_SPEED : speed;

		char response[100];
		snprintf(response, sizeof(response),
				 "Left motor received: speed = %.2f rad/s, mode = %s\r",
				 data->speed, ParseModeString(data->mode));

		HAL_UART_Transmit(&huart2, (uint8_t*)response, strlen(response), HAL_MAX_DELAY);
	}
	else
	{
		char err[] = "Parse error\r";
		HAL_UART_Transmit(&huart2, (uint8_t*)err, strlen(err), HAL_MAX_DELAY);
	}
}

void Motor_Operate()
{
	Motor_GetDirection();
	if (encoderSpeed > 0 &&
			((data->mode == Forward && direction == -1)
			|| (data->mode == Reverse && direction == 1)
			|| data->mode == Braking))
	{
		currentPWM = __HAL_TIM_GET_COMPARE(&htim3, TIM_CHANNEL_1);
		while (currentPWM > 0)
		{
			currentPWM = currentPWM - 1;
			__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, currentPWM);
			HAL_Delay(10);
		}
	}
	switch (data->mode)
	{
		case 0:	//Forward
			HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_SET);
			HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET);
			break;
		case 1:	//Reverse
			HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_RESET);
			HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);
			break;
		case 2:	//Braking
			HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_RESET);
			HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET);
			break;
		case 3:	//Floating
			HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_SET);
			HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);
			break;
	}
}

void Motor_GetDirection()
{
	int32_t currentEncoder = __HAL_TIM_GET_COUNTER(&htim4);
	int16_t delta = (int16_t)(currentEncoder - lastEn);
	if (delta > 0)
	    direction = 1;     // Quay thuận
	else if (delta < 0)
	    direction = -1;    // Quay ngược
	else
	    direction = 0;     // Không quay
	lastEn = currentEncoder;
}

char* ParseModeString(Mode mode)
{
    switch (mode)
    {
		case 0:
			return "Forward";
		case 1:
			return "Reverse";
		case 2:
			return "Braking";
		case 3:
			return "Floating";
    }
    return "";
}
/* USER CODE END 4 */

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
#ifdef USE_FULL_ASSERT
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
