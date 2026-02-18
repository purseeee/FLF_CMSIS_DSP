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
#include"arm_math.h"
#include"stdlib.h"
#include"math.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define NUM_SENSORS 9
#define CALIBRATION_TIME_MS 3000  // calibrate for 3 seconds


#define CALIB_BUTTON_PIN GPIO_PIN_15
#define RUN_BUTTON_PIN   GPIO_PIN_14
#define CALIB_BUTTON_PORT GPIOC
#define RUN_BUTTON_PORT   GPIOC

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;

/* USER CODE BEGIN PV */



//SENSOR READNIG VARIABLES

volatile int SensorIndex=0;

GPIO_TypeDef* IR_LED_PORTS[9] = { GPIOB, GPIOB, GPIOB, GPIOB, GPIOA, GPIOA, GPIOB, GPIOB, GPIOB};
uint32_t IR_LED_PINS[9] = {GPIO_PIN_12, GPIO_PIN_13, GPIO_PIN_14, GPIO_PIN_15, GPIO_PIN_12, GPIO_PIN_15, GPIO_PIN_3, GPIO_PIN_4, GPIO_PIN_5};
uint32_t SensorAdcChannel[9] = {
    ADC_CHANNEL_8, // sensor 0 → PB12
    ADC_CHANNEL_7, // sensor 1 → PB13
    ADC_CHANNEL_6, // sensor 2 → PB14
    ADC_CHANNEL_5, // sensor 3 → PB15
    ADC_CHANNEL_4, // sensor 4 → PA12
    ADC_CHANNEL_3, // sensor 5 → PA15
    ADC_CHANNEL_2, // sensor 6 → PB3
    ADC_CHANNEL_1, // sensor 7 → PA4
    ADC_CHANNEL_0, // sensor 8 → PB5
};
volatile int ADC_DONE=0;
volatile uint32_t adc_buf=0;
volatile uint32_t IR_ON[9];
volatile uint32_t IR_OFF[9];
volatile uint32_t SensorValues[9];
volatile uint32_t sensors_time;
volatile uint32_t run_time;
volatile uint32_t LastPIDTime;
volatile uint32_t signal_runtime[9];
volatile float32_t signal_runtime_f[9];




float32_t weights[9] = {-4.0f, -3.0f, -2.0f, -1.0f, 0.0f, 1.0f, 2.0f, 3.0f, 4.0f};
float32_t threshold[9] = {500.0f, 350.0f, 350.0f, 350.0f, 350.0f, 350.0f, 400.0f, 500.0f, 500.0f};
float32_t raw_mapped[9] = {0.0f};
float32_t line_position_binary[9] = {0.0f};
float32_t line_position_binary_mul_raw_mapped[9] = {0.0f};
float32_t weighted_avg;
float32_t active_sensors = 0;



float32_t min_adc[9];
float32_t max_adc[9];
float32_t scale_factor[9];
float32_t recip[9];

float32_t error = 0.0f;
float32_t previousError = 0;
float32_t pwm = 0;
float32_t correction = 0;

uint32_t base_speed = 100;
uint32_t current_speed = 20;





arm_pid_instance_f32 PID_Lily;






/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_TIM1_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM2_Init(void);
/* USER CODE BEGIN PFP */
void delay_us(uint32_t us);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */



inline void delay_us(uint32_t us){
    uint32_t start = __HAL_TIM_GET_COUNTER(&htim2);
    while ((__HAL_TIM_GET_COUNTER(&htim2) - start) < us);
}




void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc){
	if(hadc -> Instance == ADC1){
		ADC_DONE = 1;
	}

}








void wait_for_button(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState active_level) {
    // wait until pressed (active level)
    while (HAL_GPIO_ReadPin(port, pin) != active_level) { }
    HAL_Delay(40);                       // debounce press
    while (HAL_GPIO_ReadPin(port, pin) == active_level) { } // wait release
    HAL_Delay(40);
}












void ReadSensors(void)
{

	   int sensorIndex = 0;


	   ADC_ChannelConfTypeDef sConfig; // sconfig to change channels
	   //ADC_Config.SamplingTime=ADC_SAMPLETIME_480CYCLES;

//	   for(sensorIndex =0; sensorIndex<(9) ; sensorIndex++)
	   for(sensorIndex =0; sensorIndex<(9) ; sensorIndex++)
	   {
		   sConfig.Channel = SensorAdcChannel[sensorIndex]; // to update channels
		   sConfig.Rank = 1; //ADC_REGULAR_RANK_1;
		   HAL_ADC_ConfigChannel(&hadc1, &sConfig);
		   HAL_GPIO_WritePin(IR_LED_PORTS[sensorIndex], IR_LED_PINS[sensorIndex], SET);
		   delay_us(5);



	 	   HAL_ADC_Stop_DMA(&hadc1);
	 	   ADC_DONE = 0;

	 	   HAL_ADC_Start_DMA(&hadc1, (uint32_t *)&adc_buf, 1);

	 	   //callback will be triggered after conversion
	 	   // wait until conversion is complete
	 	   while (ADC_DONE == 0);

	 	  signal_runtime[sensorIndex] = adc_buf;
	 	  signal_runtime_f[sensorIndex] = signal_runtime[sensorIndex];


	 	 // SensorValues[sensorIndex]= (max_adc[sensorIndex] - signal_runtime[sensorIndex])/10;


		   if (__HAL_ADC_GET_FLAG(&hadc1, ADC_FLAG_OVR)) {
		       // Overflow happened
		       __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_OVR);  // clear it
		   }
		   HAL_GPIO_WritePin(IR_LED_PORTS[sensorIndex], IR_LED_PINS[sensorIndex], RESET);

	}
}










void CalibrateSensors(void)
{
    uint32_t start = HAL_GetTick();  // start time in ms


    // Initialize min and max arrays
    for (int i = 0; i < NUM_SENSORS; i++) {
        min_adc[i] = 4095;   // max 12-bit ADC value
        max_adc[i] = 0;
    }

    while ((HAL_GetTick() - start) < CALIBRATION_TIME_MS) {
        // Read current sensor values
        ReadSensors();

        // Update min and max
        for (int i = 0; i < NUM_SENSORS; i++) {
            float32_t val = signal_runtime_f[i];
            if (val < min_adc[i]) min_adc[i] = val;
            if (val > max_adc[i]) max_adc[i] = val;
        }
        delay_us(25);
    }

    arm_sub_f32(max_adc, min_adc, scale_factor, 9); // pre-compute scale factor

    for(int i=0 ; i < NUM_SENSORS ; i++){
        if(scale_factor[i] == 0.0f) scale_factor[i] = 1.0f;
    }

    // scale factor reciprocal to be used in normalization
    for (int i=0 ; i < NUM_SENSORS ; i++){
    	   recip[i] = 1.0f / scale_factor[i];
    }


}


void calc_line_binary(void){
	for (int i = 0; i < 9; i++) {
		        line_position_binary[i] = (signal_runtime_f[i] > threshold[i]) ? 1 : 0;
		}
}







void calculate_line_position(void)
{

	for (int i = 0; i < NUM_SENSORS; i++){

		if (signal_runtime_f[i] < min_adc[i]) signal_runtime_f[i] = min_adc[i];
		if (signal_runtime_f[i] > max_adc[i]) signal_runtime_f[i] = max_adc[i];
	}



	float32_t thousand[9] = {1000.0f,1000.0f,1000.0f,1000.0f,1000.0f,1000.0f,1000.0f,1000.0f,1000.0f};
	float32_t temp = 0.0f;


	//for normalising between 0 to 1000
	//norm value = (x - min)*1000/(max - min). The factor 1/max-min has been pre-computed in calibrate function

	arm_sub_f32(signal_runtime_f, min_adc, raw_mapped , 9);
	arm_mult_f32(raw_mapped, thousand, raw_mapped, 9);



	arm_mult_f32(raw_mapped, recip, raw_mapped, NUM_SENSORS);



	arm_mult_f32(line_position_binary, raw_mapped, line_position_binary_mul_raw_mapped, 9);
	arm_dot_prod_f32(line_position_binary_mul_raw_mapped, weights, 9, &error);
	arm_dot_prod_f32(line_position_binary, line_position_binary, 9, &temp);

	error = error/temp;






}














void setMotorSpeed(uint8_t motor, float32_t speed)
{
	// tim1 ch1- left front, ch2- left back, ch3-right front, ch4- right back
    uint16_t pwm = (uint16_t)fabsf(speed);
    if (pwm > 200) pwm = 200;  // Limit max speed

    if (motor == 0) {  // Left motor
        if (speed < 0) {
            TIM1->CCR3 = 0;
            TIM1->CCR4 = pwm;
        } else {
            TIM1->CCR3 = pwm;
            TIM1->CCR4 = 0;
        }
    }
    else if (motor == 1) {  // Right motor
        if (speed < 0) {
            TIM1->CCR2 = pwm;
            TIM1->CCR1 = 0;
        } else {
            TIM1->CCR2 = 0;
            TIM1->CCR1 = pwm;
        }
    }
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
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_Base_Start(&htim2);

  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);





  PID_Lily.Kp = 0.08f;
  PID_Lily.Kd = 0.1f;
  PID_Lily.Ki = 0.0f;


  arm_pid_init_f32(&PID_Lily, 1);  // 1 = reset state



  wait_for_button(CALIB_BUTTON_PORT, CALIB_BUTTON_PIN, GPIO_PIN_SET); // wait indefinitely for button press
  HAL_Delay(300);
  CalibrateSensors(); // start calibration for 3 seconds


  wait_for_button(RUN_BUTTON_PORT, RUN_BUTTON_PIN, GPIO_PIN_SET); // wait indefinitely for run button press
  HAL_Delay(300);



  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

	  ReadSensors();
	  calc_line_binary();

	  // Check if any sensor is active
	  arm_dot_prod_f32(line_position_binary, line_position_binary, 9, &active_sensors);


	  // Only compute line position if at least one sensor is active
	  if (active_sensors > 0) {
	      calculate_line_position();
	  }

	  else {
	      // No sensors active — use previous error to continue turning
	      if (previousError >= 0) {
	          error = 4.0f;    // steer right
	      }

	      else {
	          error = -4.0f;   // steer left
	      }
	  }


	  //slowly ramp the speed in the beginning
	  if (current_speed < base_speed){
		  current_speed++;
	  }


	  correction = arm_pid_f32(&PID_Lily, error);

	  setMotorSpeed(0, base_speed - correction);
	  setMotorSpeed(1, base_speed + correction);


	  previousError = error;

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
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 192;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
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
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_480CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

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
  htim1.Init.Prescaler = 240-1;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 200-1;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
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
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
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
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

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
  htim2.Init.Prescaler = 96-1;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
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
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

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
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_10|GPIO_PIN_12
                          |GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15|GPIO_PIN_3
                          |GPIO_PIN_4|GPIO_PIN_5, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_12|GPIO_PIN_15, GPIO_PIN_RESET);

  /*Configure GPIO pins : PC13 PC14 PC15 */
  GPIO_InitStruct.Pin = GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PB1 PB2 PB10 PB12
                           PB13 PB14 PB15 PB3
                           PB4 PB5 */
  GPIO_InitStruct.Pin = GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_10|GPIO_PIN_12
                          |GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15|GPIO_PIN_3
                          |GPIO_PIN_4|GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PA12 PA15 */
  GPIO_InitStruct.Pin = GPIO_PIN_12|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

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
