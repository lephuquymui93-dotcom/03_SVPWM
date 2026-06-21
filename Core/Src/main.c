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
#include "stm32f4xx.h"                  // Device header
#include "math.h"
#include "i2c-lcd.h"
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim8;

DMA_HandleTypeDef hdma_tim1_up;
DMA_HandleTypeDef hdma_tim8_up;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */

float Vdc = 24.0;

float Vref = 13.8;
float angle = -90;

float Ts = 0.02;
float m = 0.8625;

int f_switch = 10000;
int f_base = 50;
uint8_t samples = 200; // samples = f_switch / f_base

int i = 0;

float alpha = 30.0;
float alpha_rad = M_PI/6;

char sec = 5;
char reg = 2;

float S[6][200];
uint16_t CCR[6][200]; //CCR[0]->[5]: a1 a2 b1 b2 c1 c2

uint16_t SW1_threephase[600];
uint16_t SW2_threephase[600];

uint8_t  sw1_index = 0;
uint8_t  sw2_index = 0;

uint16_t adc_buffer[3];
float ia_sample, ib_sample, ic_sample;

char line1[17] = {0};
char line2[17] = {0};

#define NUM_SAMPLE 64
float ia[NUM_SAMPLE];
float ib[NUM_SAMPLE];
float ic[NUM_SAMPLE];

volatile uint16_t sample_index = 0;
volatile uint8_t  sample_flag  = 0;

char msg[50];

volatile uint8_t fault_flag = 0;
char faultName[30];

uint8_t rxIndex = 0;
uint8_t rxByte;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_TIM1_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM8_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM2_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */
void GPIO_Init(void);
void Timer1_init(void);

void Calc_Angle(void);
void Calc_Sector(void);
void Calc_Alpha(void);
void Calc_Region(void);
void Calc_Time(void);
void Mapping(void);
void Start_DMA_Burst(void);
//DMA callback creation function prototype
void XferCpltCallback(DMA_HandleTypeDef *hdma);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */


void Calc_Angle(void)
{
	float base_angle = 360.00/(f_switch/f_base);
	angle = angle + base_angle;
	if (angle > 180)	angle = angle - 360.00;
}

void Calc_Sector(void)
{
	if (angle >=    0 && angle <=  60)   sec = 1;
	if (angle >    60 && angle <=  120)  sec = 2;
	if (angle >   120 && angle <=  180)  sec = 3;
	if (angle >= -180 && angle <= -120)  sec = 4;
	if (angle >  -120 && angle <=  -60)  sec = 5;
	if (angle >   -60 && angle <=    0)  sec = 6;

}

void Calc_Alpha(void)
{
	switch (sec)
	{
		case 1:
			alpha = angle;
			break;
		case 2:
			alpha = angle - 60;
			break;
		case 3:
			alpha = angle - 120;
			break;
		case 4:
			alpha = angle + 180;
			break;
		case 5:
			alpha = angle + 120;
			break;
		case 6:
			alpha = angle + 60;
			break;
	}
	alpha_rad = alpha*M_PI/180;
}

void Calc_Region(void)
{
	m = Vref/((2.0/3)*Vdc);
	float m1 = (2*m*sinf(M_PI/3 - alpha_rad))/sqrtf(3);
	float m2 = (2*m*sinf(alpha_rad))/sqrtf(3);
	if (m1 < 0.5 && m2 < 0.5 && (m1+m2) < 0.5)
		reg = 1;
	if (m1 < 0.5 && m2 < 0.5 && (m1+m2) > 0.5)
		reg = 2;
	if (m1 > 0.5)
		reg = 3;
	if (m2 > 0.5)
		reg = 4;
}

void Calc_Time(void)
{
	float Ta, Tb, Tc;
	switch (reg)
	{
		case 1:
			Ta = 4/sqrtf(3)*m*Ts*sinf(M_PI/3 - alpha_rad);
			Tb = Ts - 4/sqrtf(3)*m*Ts*sinf(M_PI/3 + alpha_rad);
			Tc = 4/sqrtf(3)*m*Ts*sinf(alpha_rad);
			S[0][i] = Ta/4+Tc/4+Tb/4;
			S[1][i] = Ta/2+Tc/2+Tb/4+Tb/2;
			S[2][i] = Tc/4+Tb/4;
			S[3][i] = Tc/2+Ta/4+Tb/4+Tb/2;
			S[4][i] = Tb/4;
			S[5][i] = Tb/4+Tb/2+Ta/4+Tc/4;
			break;
		case 2:
			Ta = Ts - 4/sqrtf(3)*m*Ts*sinf(alpha_rad);
			Tb = 4/sqrtf(3)*m*Ts*sinf(M_PI/3 + alpha_rad) - Ts;
			Tc = Ts - 4/sqrtf(3)*m*Ts*sinf(M_PI/3 - alpha_rad);
			S[0][i] = Tc/4+Ta/4+Tb/2;
			S[1][i] = (Ta+Tb+Tc)/2;
			S[2][i] = Tc/4;
			S[3][i] = Tc/2+Tb/2+Ta/4;
			S[4][i] = 0;
			S[5][i] = Ta/4+Tc/4;
			break;
		case 3:
			Ta = 2*Ts - 4/sqrtf(3)*m*Ts*sinf(M_PI/3 + alpha_rad);
			Tb = 4/sqrtf(3)*m*Ts*sinf(alpha_rad);
			Tc = 4/sqrtf(3)*m*Ts*sinf(M_PI/3 - alpha_rad) - Ts;
			S[0][i] = Tb/2+Tc/2+Ta/4;
			S[1][i] = (Ta+Tb+Tc)/2;
			S[2][i] = 0;
			S[3][i] = Tb/2+Ta/4;
			S[4][i] = 0;
			S[5][i] = Ta/4;
			break;
		case 4:
			Ta = 4/sqrtf(3)*m*Ts*sinf(alpha_rad) - Ts;
			Tb = 4/sqrtf(3)*m*Ts*sinf(M_PI/3 - alpha_rad);
			Tc = 2*Ts - 4/sqrtf(3)*m*Ts*sinf(M_PI/3 + alpha_rad);
			S[0][i] = Tb/2+Ta/2+Tc/4;
			S[1][i] = (Ta+Tb+Tc)/2;
			S[2][i] = Ta/2+Tc/4;
			S[3][i] = (Ta+Tb+Tc)/2;
			S[4][i] = 0;
			S[5][i] = Tc/4;
			break;
	}

}

void Mapping(void)
{
	switch (sec)
	{
		case 1:
			CCR[0][i] = (uint16_t)lround(S[0][i]/(Ts/2)*3600);
			CCR[1][i] = (uint16_t)lround(S[1][i]/(Ts/2)*3600);
			CCR[2][i] = (uint16_t)lround(S[2][i]/(Ts/2)*3600);
			CCR[3][i] = (uint16_t)lround(S[3][i]/(Ts/2)*3600);
			CCR[4][i] = (uint16_t)lround(S[4][i]/(Ts/2)*3600);
			CCR[5][i] = (uint16_t)lround(S[5][i]/(Ts/2)*3600);
			break;
		case 2:
			CCR[0][i] = (uint16_t)lround((Ts/2 - S[3][i])/(Ts/2)*3600);
			CCR[1][i] = (uint16_t)lround((Ts/2 - S[2][i])/(Ts/2)*3600);
			CCR[2][i] = (uint16_t)lround((Ts/2 - S[5][i])/(Ts/2)*3600);
			CCR[3][i] = (uint16_t)lround((Ts/2 - S[4][i])/(Ts/2)*3600);
			CCR[4][i] = (uint16_t)lround((Ts/2 - S[1][i])/(Ts/2)*3600);
			CCR[5][i] = (uint16_t)lround((Ts/2 - S[0][i])/(Ts/2)*3600);
			break;
		case 3:
			CCR[0][i] = (uint16_t)lround(S[4][i]/(Ts/2)*3600);
			CCR[1][i] = (uint16_t)lround(S[5][i]/(Ts/2)*3600);
			CCR[2][i] = (uint16_t)lround(S[0][i]/(Ts/2)*3600);
			CCR[3][i] = (uint16_t)lround(S[1][i]/(Ts/2)*3600);
			CCR[4][i] = (uint16_t)lround(S[2][i]/(Ts/2)*3600);
			CCR[5][i] = (uint16_t)lround(S[3][i]/(Ts/2)*3600);
			break;
		case 4:
			CCR[0][i] = (uint16_t)lround((Ts/2 - S[1][i])/(Ts/2)*3600);
			CCR[1][i] = (uint16_t)lround((Ts/2 - S[0][i])/(Ts/2)*3600);
			CCR[2][i] = (uint16_t)lround((Ts/2 - S[3][i])/(Ts/2)*3600);
			CCR[3][i] = (uint16_t)lround((Ts/2 - S[2][i])/(Ts/2)*3600);
			CCR[4][i] = (uint16_t)lround((Ts/2 - S[5][i])/(Ts/2)*3600);
			CCR[5][i] = (uint16_t)lround((Ts/2 - S[4][i])/(Ts/2)*3600);
			break;
		case 5:
			CCR[0][i] = (uint16_t)lround(S[2][i]/(Ts/2)*3600);
			CCR[1][i] = (uint16_t)lround(S[3][i]/(Ts/2)*3600);
			CCR[2][i] = (uint16_t)lround(S[4][i]/(Ts/2)*3600);
			CCR[3][i] = (uint16_t)lround(S[5][i]/(Ts/2)*3600);
			CCR[4][i] = (uint16_t)lround(S[0][i]/(Ts/2)*3600);
			CCR[5][i] = (uint16_t)lround(S[1][i]/(Ts/2)*3600);
			break;
		case 6:
			CCR[0][i] = (uint16_t)lround((Ts/2 - S[5][i])/(Ts/2)*3600);
			CCR[1][i] = (uint16_t)lround((Ts/2 - S[4][i])/(Ts/2)*3600);
			CCR[2][i] = (uint16_t)lround((Ts/2 - S[1][i])/(Ts/2)*3600);
			CCR[3][i] = (uint16_t)lround((Ts/2 - S[0][i])/(Ts/2)*3600);
			CCR[4][i] = (uint16_t)lround((Ts/2 - S[3][i])/(Ts/2)*3600);
			CCR[5][i] = (uint16_t)lround((Ts/2 - S[2][i])/(Ts/2)*3600);
			break;
	}
}

void Start_DMA_Burst(void)
{
    HAL_DMA_Start_IT(&hdma_tim1_up, (uint32_t)&SW1_threephase, (uint32_t)&TIM1->DMAR, 600);
    TIM1->DIER |= TIM_DIER_UDE;  // Enable Update DMA Request

    HAL_DMA_Start_IT(&hdma_tim8_up, (uint32_t)&SW2_threephase, (uint32_t)&TIM8->DMAR, 600);
    TIM8->DIER |= TIM_DIER_UDE;
}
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
  MX_DMA_Init();
  MX_TIM1_Init();
  MX_ADC1_Init();
  MX_TIM8_Init();
  MX_I2C1_Init();
  MX_TIM2_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */

  HAL_UART_Receive_IT(&huart1,&rxByte,1);

  for (i = 0; i < samples; i++)
  {
   	  Calc_Sector();
   	  Calc_Alpha();
   	  Calc_Region();
   	  Calc_Time();
   	  Mapping();
   	  Calc_Angle();
  }

  for (i = 0; i < samples; i++)
  {
	  SW1_threephase[i * 3 + 0] = CCR[0][i];
	  SW1_threephase[i * 3 + 1] = CCR[2][i];
	  SW1_threephase[i * 3 + 2] = CCR[4][i];

	  SW2_threephase[i * 3 + 0] = CCR[1][i];
	  SW2_threephase[i * 3 + 1] = CCR[3][i];
	  SW2_threephase[i * 3 + 2] = CCR[5][i];
  }

    TIM1->CCR1 = CCR[0][0];
    TIM1->CCR2 = CCR[2][0];
    TIM1->CCR3 = CCR[4][0];
    TIM8->CCR1 = CCR[1][0];
    TIM8->CCR2 = CCR[3][0];
    TIM8->CCR3 = CCR[5][0];

    //Initialize LCD
    lcd_init();
    lcd_clear();

    lcd_put_cur(0,0);
    lcd_send_string("DO AN TOT NGHIEP");

    lcd_put_cur(1,0);
    lcd_send_string("FAULT  DIAGNOSIS");

    HAL_Delay(1000);
//    static uint32_t previousTick;

    // Start PWM
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3);

    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);
    HAL_TIMEx_PWMN_Start(&htim8, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_2);
    HAL_TIMEx_PWMN_Start(&htim8, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_3);
    HAL_TIMEx_PWMN_Start(&htim8, TIM_CHANNEL_3);

    HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_buffer, 3);
    HAL_TIM_Base_Start(&htim2);

		hdma_tim1_up.XferCpltCallback = &XferCpltCallback;
		hdma_tim8_up.XferCpltCallback = &XferCpltCallback;
    Start_DMA_Burst();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

	  if(sample_flag == 1)
	  {
	      sample_flag = 0;

	      HAL_UART_Transmit(&huart1, (uint8_t*)"START,40\r\n", 10, 100);
	      HAL_Delay(1);
	      for(int k = 0; k < NUM_SAMPLE; k++)
	      {
	          sprintf(msg, "%.4f,%.4f,%.4f\r\n", ia[k], ib[k], ic[k]);
	          HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
	      }

	      HAL_UART_Transmit(&huart1, (uint8_t*)"END\r\n", 5, 100);
	  }

	  if(fault_flag)
	  {
		  fault_flag = 0;

	      lcd_clear();

	      lcd_put_cur(0,0);
	      lcd_send_string("FAULT STATE");

	      lcd_put_cur(1,0);
	      lcd_send_string(faultName);
	  }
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
  RCC_OscInitStruct.PLL.PLLN = 72;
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

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ENABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T2_TRGO;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 3;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = 2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_2;
  sConfig.Rank = 3;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_CENTERALIGNED1;
  htim1.Init.Period = 3600;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 1;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 50;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */
  TIM1->DCR = (2 << 8) | 13; // DBL = 3 transfer, DBA = TIM1_CCR1
  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 30-1;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 1200;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM8 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM8_Init(void)
{

  /* USER CODE BEGIN TIM8_Init 0 */

  /* USER CODE END TIM8_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM8_Init 1 */

  /* USER CODE END TIM8_Init 1 */
  htim8.Instance = TIM8;
  htim8.Init.Prescaler = 0;
  htim8.Init.CounterMode = TIM_COUNTERMODE_CENTERALIGNED1;
  htim8.Init.Period = 3600;
  htim8.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim8.Init.RepetitionCounter = 1;
  htim8.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim8) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim8, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim8) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim8, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 50;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim8, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM8_Init 2 */
  TIM8->DCR = (2 << 8) | 13; // DBL = 3 transfer, DBA = TIM8_CCR1
  /* USER CODE END TIM8_Init 2 */
  HAL_TIM_MspPostInit(&htim8);

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 57600;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA2_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);
  /* DMA2_Stream1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream1_IRQn);
  /* DMA2_Stream5_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream5_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */
  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{

}
void XferCpltCallback(DMA_HandleTypeDef *hdma)
{
    if (hdma->Instance == hdma_tim1_up.Instance)
    	HAL_DMA_Start_IT(&hdma_tim1_up, (uint32_t)&SW1_threephase, (uint32_t)&TIM1->DMAR, 600);
    else
    if (hdma->Instance == hdma_tim8_up.Instance)
    	HAL_DMA_Start_IT(&hdma_tim8_up, (uint32_t)&SW2_threephase, (uint32_t)&TIM8->DMAR, 600);
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
	 //  Read ADC and convert to current and voltage values
	ia_sample = ((((float)adc_buffer[0]) * 3.3f / 4095.0f) - 2.5f) / 0.185f;
	ib_sample = ((((float)adc_buffer[1]) * 3.3f / 4095.0f) - 2.5f) / 0.185f;
	ic_sample = ((((float)adc_buffer[2]) * 3.3f / 4095.0f) - 2.5f) / 0.185f;

	if(sample_flag == 0)
	{
		ia[sample_index] = ia_sample;
		ib[sample_index] = ib_sample;
		ic[sample_index] = ic_sample;
		sample_index++;

		if(sample_index >= NUM_SAMPLE)
		{
			sample_index = 0;
			sample_flag = 1;
		}
	}
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if(huart->Instance == USART1)
    {
        if(rxByte == '\n')
        {
            faultName[rxIndex] = '\0';
            fault_flag = 1;
            rxIndex = 0;
        }
        else
        {
            if(rxIndex < sizeof(faultName)-1)
            {
                faultName[rxIndex++] = rxByte;
            }
        }

        HAL_UART_Receive_IT(&huart1,&rxByte,1);
    }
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
