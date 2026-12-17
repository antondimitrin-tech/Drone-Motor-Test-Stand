/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define BUFFER_SIZE 64

#define CAPTURE_SIZE 32
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim8;
DMA_HandleTypeDef hdma_tim8_ch3;

UART_HandleTypeDef huart4;
UART_HandleTypeDef huart1;
DMA_HandleTypeDef hdma_uart4_rx;
DMA_HandleTypeDef hdma_usart1_tx;
DMA_HandleTypeDef hdma_usart1_rx;

/* USER CODE BEGIN PV */
char tx_buffer[BUFFER_SIZE];
char receive_buffer[BUFFER_SIZE];
uint8_t dma_buffer[BUFFER_SIZE];

char message[BUFFER_SIZE];

uint16_t volatile throttle = 0; // Initialise throttle to minimum
uint8_t telem_flag = 0;

uint32_t capture_buffer[CAPTURE_SIZE]; // Initialise array that stores the telemetry periods
uint8_t volatile n_captured = 0;
uint8_t volatile dshot_rx_error = 0;

uint32_t volatile rpm = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_UART4_Init(void);
static void MX_TIM8_Init(void);
static void MX_TIM4_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
int _write(int fd, char* ptr, int len) {
  HAL_StatusTypeDef hstatus;

  if (fd == 1 || fd == 2) {
    hstatus = HAL_UART_Transmit(&huart1, (uint8_t *) ptr, len, HAL_MAX_DELAY);
    if (hstatus == HAL_OK)
      return len;
    else
      return -1;
  }
  return -1;
}

void process_message(char *message) {

	char static send[BUFFER_SIZE];
	uint8_t n;

	if (strcmp(message, "arm") == 0) {
			throttle = 0;

			n = snprintf(send,BUFFER_SIZE,"armed\n");

	} else {// Convert message which consists of just the throttle percentage to the value sent in the DShot frame (48 to 2047)
		uint8_t throttle_percent = atoi(message);

		if (throttle_percent <= 100) {


			throttle = 48 + (throttle_percent*1999)/100;
			//printf("%u percent throttle entered\n",throttle_percent);


			n = snprintf(send,BUFFER_SIZE,"%u percent throttle entered\n",throttle_percent);

		} else{
			//printf("Invalid throttle entered\n");
			n = snprintf(send,BUFFER_SIZE,"Invalid throttle entered\n");

		}
	}
	HAL_UART_Transmit_DMA(&huart1,(uint8_t*)send,n);

}

void process_character(char ch) {
	static uint32_t length = 0;
	switch (ch) {
	case '\0':
	case '\r':
	case '\n':
		// Echo message for debugging
		// uint8_t n = snprintf(message,BUFFER_SIZE,"Received: %s\n", receive_buffer);
		// HAL_UART_Transmit_DMA(&huart1,(uint8_t*)message,n);

		//printf(message);

		process_message(receive_buffer);

		receive_buffer[0] = '\0';
		length = 0;
		break;
	default:
		if (length + 1 < BUFFER_SIZE) {
			receive_buffer[length] = ch;
			++length;
			receive_buffer[length] = '\0'; // Must terminate string
		}
	}
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t offset) {

	static uint16_t last_offset = 0;


	if (huart->Instance == USART1)
	{
		// Ignore if called twice (which will happen on every half buffer)
		if (offset != last_offset) {

			// If wrap around (expecting offset = 32, last offset = 64) reset last_offset
			if (offset < last_offset)
				last_offset = 0;

			while (last_offset < offset) {
				process_character((char) dma_buffer[last_offset]);
				++last_offset;
			}

		}
//		if (HAL_UARTEx_GetRxEventType(huart) == HAL_UART_RXEVENT_IDLE)
//		        {
//				sprintf(message,"Received,%s",received_buffer); //Check if message needs to be initialised, may move this into function
//				HAL_UART_Transmit_DMA(&huart1,(uint8_t*)message,sizeof(message) - 1);
//		        }
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
	printf("UART Error\n");
	Error_Handler();
}




// DShot Driver start
static uint32_t bit1_ccr;
static uint32_t bit0_ccr;

static uint32_t telem_ccr;

void DShot_Init(TIM_HandleTypeDef *htim) // Calculate the ccr register values from the PWM period for DShot300. This makes the driver portable.
{
	uint32_t period = __HAL_TIM_GET_AUTORELOAD(htim) + 1U; // Get PWM period

	bit0_ccr = period * 3U / 8U; // Duty cycle representing 0
	bit1_ccr = period * 6U / 8U; // Duty cycle representing 1

	// Calculate timer period for a single bit during input capture
	uint32_t tim_clock = HAL_RCC_GetPCLK2Freq();

	// TIM8 clock doubles if APB2 prescaler is not 1. Currently unnecessary since prescaler is 0.
	if ((RCC->CFGR & RCC_CFGR_PPRE2) != 0)
	{
	    tim_clock *= 2;
	}

	uint32_t prescaler = htim8.Instance->PSC;

	uint32_t tick_freq = tim_clock/(prescaler + 1);

	telem_ccr = tick_freq/1000000U * 8U / 3U; // Period should be 2.667us for DShot300 telemetry.

	HAL_TIM_Base_Start_IT(&htim4);
}

void Create_DShot_Frame(uint32_t *pwm_buffer, uint16_t throttle, uint8_t telem_flag) {

	uint16_t value = (throttle << 1) | telem_flag; // Append the telem_flag bit to throttle. Throttle must be represented by a 11 bit value.

	uint16_t checksum = (~(value ^ (value >> 4) ^ (value >> 8))) & 0x0F;

	uint16_t frame = (value << 4) | checksum; // fill in the remaining bits of value with the checksum

	for (int i = 0; i < 16; ++i) // Iterate through the 16 frame bits.
	    {
	        if (frame & (1U << i)) pwm_buffer[15-i] = bit1_ccr;
	        else pwm_buffer[15-i] = bit0_ccr;
	    }

	pwm_buffer[16] = 0, pwm_buffer[17] = 0; // Set a low period of 2 PWM periods at the end of the frame to prevent overriding the frame while it is send

}
// DShot Driver end


void Send_DShot_Frame(uint16_t throttle, uint8_t telem_flag) {
	static uint32_t pwm_buffer[18];
	Create_DShot_Frame(pwm_buffer, throttle, telem_flag);
	HAL_TIM_PWM_Start_DMA(&htim8,TIM_CHANNEL_3,pwm_buffer,18);
}


uint32_t PROCESS_DSHOT_TELEM(uint32_t capture_buffer[CAPTURE_SIZE], uint8_t n_captured) {
	uint8_t bit_value = 0;

	uint32_t bit_index = 0;

	uint32_t width;

	uint32_t telem_frame = 0;

	uint32_t gcr_frame = 0;

	uint8_t extended_flag = 0;

	uint32_t frequency = 0;

	for (int i = 0; i+1 < n_captured; ++i) {

		width = (capture_buffer[i+1] - capture_buffer[i] + telem_ccr/2)/telem_ccr;

		telem_frame <<= width;

		if (bit_value) {
				telem_frame |= (1 << width) - 1;
		}

		bit_index += width;

		bit_value ^= 1U;
	}

	width = 21 - bit_index;

	telem_frame <<= width;

	if (bit_value) {
		telem_frame |= ((1 << width) - 1);
	}

	gcr_frame = (telem_frame ^ (telem_frame >> 1));

	static const uint8_t gcr_decode[32] = {
		    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
		    0xFF, 0x09, 0x0A, 0x0B, 0xFF, 0x0D, 0x0E, 0x0F,
		    0xFF, 0xFF, 0x02, 0x03, 0xFF, 0x05, 0x06, 0x07,
		    0xFF, 0x00, 0x08, 0x01, 0xFF, 0x04, 0x0C, 0xFF
		};

	uint8_t symbol3 = gcr_decode[(gcr_frame >> 15) & 0x1F];
	uint8_t symbol2 = gcr_decode[(gcr_frame >> 10) & 0x1F];
	uint8_t symbol1 = gcr_decode[(gcr_frame >> 5)  & 0x1F];
	uint8_t symbol0 = gcr_decode[ gcr_frame        & 0x1F];

	if (symbol3 != 0 && !(symbol3 & 1U)) {
		extended_flag = 1;
	}

	if (extended_flag) {
		// printf("Extended DShot");
		return 0;
	} else {
		uint16_t eRPM = (symbol3 << 8) | (symbol2 << 4) | symbol1;

		uint8_t crc = (~(eRPM ^ (eRPM >> 4) ^ (eRPM >> 8))) & 0x0F;

		if (crc == symbol0) {

			if (!(eRPM == 0xFFF)) {
				frequency = 1000000U/((eRPM & 0x1FF) << (eRPM >> 9));
			}
			return frequency;
		} else {
			// Handle transmission error
			// printf("DShot Telemetry Error");
			return 0;
		}
	}
}

HAL_StatusTypeDef PWM_OUTPUT_to_PWM_INPUT(void) {
	// Disable channel 3
	CLEAR_BIT(htim8.Instance->CCER, TIM_CCER_CC3E);

	// The following two must come after disabling the channel!
	// Stop the timer counter
	__HAL_TIM_DISABLE(&htim8);

		// Disable timer DMA requests
	__HAL_TIM_DISABLE_DMA(&htim8, TIM_DMA_CC3);

	// Set input parameters
	TIM_IC_InitTypeDef sConfigIC = {0};

	sConfigIC.ICPolarity  = TIM_ICPOLARITY_BOTHEDGE;
	sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
	sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
	sConfigIC.ICFilter    = 0;

	if (HAL_TIM_IC_ConfigChannel(&htim8, &sConfigIC, TIM_CHANNEL_3) != HAL_OK) {
	    return HAL_ERROR;
	}

	// Set ARR such that it is exceeded after 0.1ms for the timeout.
	__HAL_TIM_SET_AUTORELOAD(&htim8, 16799);
	__HAL_TIM_SET_COUNTER(&htim8, 0);

	// Generate update event to set ARR value since ARR preload is enabled.
	HAL_TIM_GenerateEvent(&htim8, TIM_EVENTSOURCE_UPDATE);

	// Set DMA mode to peripheral to memory

	hdma_tim8_ch3.Init.Direction = DMA_PERIPH_TO_MEMORY;


	if (HAL_DMA_Init(&hdma_tim8_ch3) != HAL_OK) {
	      return HAL_ERROR;
	  }

	// Ensure capture/compare requests occur on capture events
	CLEAR_BIT(htim8.Instance->CR2, TIM_CR2_CCDS);

	// Clear any existing capture/compare flags
	__HAL_TIM_CLEAR_FLAG(&htim8, TIM_FLAG_UPDATE | TIM_FLAG_CC3 | TIM_FLAG_CC3OF);

	// Enable timer update event. This lets us trigger a timeout when ARR is exceeded.
	__HAL_TIM_ENABLE_IT(&htim8, TIM_IT_UPDATE);


	return HAL_OK;
}

HAL_StatusTypeDef PWM_INPUT_to_PWM_OUTPUT(void) {
	// Disable channel 3
	CLEAR_BIT(htim8.Instance->CCER, TIM_CCER_CC3E);

	// Stop the timer counter
	__HAL_TIM_DISABLE(&htim8);

	// Disable timer DMA requests
	__HAL_TIM_DISABLE_DMA(&htim8, TIM_DMA_CC3);

	// Set output parameters
	TIM_OC_InitTypeDef sConfigOC = {0};

	sConfigOC.OCMode       = TIM_OCMODE_PWM1;
	sConfigOC.Pulse        = 0;
	sConfigOC.OCPolarity   = TIM_OCPOLARITY_LOW;
	sConfigOC.OCNPolarity  = TIM_OCNPOLARITY_HIGH;
	sConfigOC.OCFastMode   = TIM_OCFAST_DISABLE;
	sConfigOC.OCIdleState  = TIM_OCIDLESTATE_SET;
	sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;

	HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_3);

	// Set ARR back to 559
	__HAL_TIM_SET_AUTORELOAD(&htim8, 0x22F);
	__HAL_TIM_SET_COUNTER(&htim8, 0);

	// Generate update event to set ARR value since ARR preload is enabled.
	HAL_TIM_GenerateEvent(&htim8, TIM_EVENTSOURCE_UPDATE);

	// Set DMA mode to peripheral to memory

	hdma_tim8_ch3.Init.Direction = DMA_MEMORY_TO_PERIPH;


	if (HAL_DMA_Init(&hdma_tim8_ch3) != HAL_OK)
	  {
	      return HAL_ERROR;
	  }

	// Clear any existing capture/compare flags
	__HAL_TIM_CLEAR_FLAG(&htim8, TIM_FLAG_UPDATE | TIM_FLAG_CC3 | TIM_FLAG_CC3OF);

	return HAL_OK;
}

// Once DMA stops loading CCR values into preload (2 periods after the frame is loaded) switch to GPIO input to receive telemetry
void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM8 && htim->Channel == HAL_TIM_ACTIVE_CHANNEL_3) {
        if (PWM_OUTPUT_to_PWM_INPUT() != HAL_OK) {
            dshot_rx_error = 1;
            return;
        }

        if (HAL_TIM_IC_Start_DMA(&htim8,TIM_CHANNEL_3,capture_buffer,CAPTURE_SIZE) != HAL_OK) {
            dshot_rx_error = 1;
        }
    }


}

// Timer interrup every 1ms triggers sending of DShot frame
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
	if (htim->Instance == TIM4) {
	    	Send_DShot_Frame(throttle, telem_flag);
	}

	// Bidirectional DShot telemetry timeout occurs
	if (htim->Instance == TIM8) {

		// Disable further timeout interrupts
		__HAL_TIM_DISABLE_IT(htim, TIM_IT_UPDATE);

		// Disable further capture DMA requests
		__HAL_TIM_DISABLE_DMA(htim, TIM_DMA_CC3);

		// Determine number of captured edges
		n_captured = CAPTURE_SIZE -
		__HAL_DMA_GET_COUNTER(&hdma_tim8_ch3);

		// Stop reception
		HAL_TIM_IC_Stop_DMA(htim, TIM_CHANNEL_3);


		// process received telemetry and calculate motor mechanical rpm
		rpm = PROCESS_DSHOT_TELEM(capture_buffer, n_captured)* 60/7;

		if (PWM_INPUT_to_PWM_OUTPUT() != HAL_OK) {
			dshot_rx_error = 1;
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
  MX_USART1_UART_Init();
  MX_UART4_Init();
  MX_TIM8_Init();
  MX_TIM4_Init();
  /* USER CODE BEGIN 2 */
  //HAL_UARTEx_ReceiveToIdle_DMA(&huart4, (uint8_t*) &dma_buffer, BUFFER_SIZE);
  HAL_UARTEx_ReceiveToIdle_DMA(&huart1, (uint8_t*) &dma_buffer, BUFFER_SIZE);

  DShot_Init(&htim8);


  uint32_t now = 0, next_tick = 1000;

  printf("Starting\n");

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	now = HAL_GetTick();
	if (now >= next_tick) {
		next_tick = now + 1000;



		sprintf(tx_buffer, "RPM = %lu, error status: %u\n", rpm, dshot_rx_error); // CHANGE
		HAL_UART_Transmit_DMA(&huart1,(uint8_t*)tx_buffer,sizeof(tx_buffer) - 1); // tx_buffer is a space in memory allocated to be sent via DMA at baud rate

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
  RCC_OscInitStruct.PLL.PLLN = 168;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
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

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 1;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 41999;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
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
  htim8.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim8.Init.Period = 559;
  htim8.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim8.Init.RepetitionCounter = 0;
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
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim8, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_LOW;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_SET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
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
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim8, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM8_Init 2 */

  /* USER CODE END TIM8_Init 2 */
  HAL_TIM_MspPostInit(&htim8);

}

/**
  * @brief UART4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_UART4_Init(void)
{

  /* USER CODE BEGIN UART4_Init 0 */

  /* USER CODE END UART4_Init 0 */

  /* USER CODE BEGIN UART4_Init 1 */

  /* USER CODE END UART4_Init 1 */
  huart4.Instance = UART4;
  huart4.Init.BaudRate = 115200;
  huart4.Init.WordLength = UART_WORDLENGTH_8B;
  huart4.Init.StopBits = UART_STOPBITS_1;
  huart4.Init.Parity = UART_PARITY_NONE;
  huart4.Init.Mode = UART_MODE_TX_RX;
  huart4.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart4.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN UART4_Init 2 */

  /* USER CODE END UART4_Init 2 */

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
  huart1.Init.BaudRate = 115200;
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
  __HAL_RCC_DMA1_CLK_ENABLE();
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream2_IRQn);
  /* DMA2_Stream2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream2_IRQn);
  /* DMA2_Stream4_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream4_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream4_IRQn);
  /* DMA2_Stream7_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream7_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream7_IRQn);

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
  __HAL_RCC_GPIOC_CLK_ENABLE();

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
