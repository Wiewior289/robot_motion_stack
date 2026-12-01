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
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "usbd_cdc_if.h"
#include "czar_protocol.h"
#include "robot_motion_bench.h"
#include "robot_motion_led.h"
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

/* USER CODE BEGIN PV */
#define CZAR_RX_CHUNK_SIZE 256U

typedef enum
{
  CZAR_TX_IDLE = 0U,
  CZAR_TX_PENDING,
  CZAR_TX_IN_FLIGHT
} CzarTxState;

static CzarParser czar_parser;
static uint8_t czar_rx_chunk[CZAR_RX_CHUNK_SIZE];

static RobotMotionBench motion_bench;
static uint8_t czar_tx_buffer[CZAR_RESPONSE_MAX_FRAME_SIZE];
static uint16_t czar_tx_length = 0U;
static uint32_t czar_pending_rx_us = 0U;
static CzarTxState czar_tx_state = CZAR_TX_IDLE;

static volatile uint32_t czar_requests_rejected_while_tx_busy = 0U;
static volatile uint32_t czar_tx_submit_failures = 0U;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void CZAR_TIM2_Init(void);
static void CZAR_OnFrame(void *context, const CzarRequest *request);
static void CZAR_TxPump(void);
static uint32_t MotionBench_NowUs(void *context);
static uint8_t MotionBench_ScheduleLed(void *context, uint8_t action);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void CZAR_TIM2_Init(void)
{
  RCC_ClkInitTypeDef clock_config = {0};
  uint32_t flash_latency = 0U;
  uint32_t timer_clock_hz;

  HAL_RCC_GetClockConfig(&clock_config, &flash_latency);
  timer_clock_hz = HAL_RCC_GetPCLK1Freq();

  /* APB timer clock is doubled when the APB prescaler is not DIV1. */
  if (clock_config.APB1CLKDivider != RCC_HCLK_DIV1)
  {
    timer_clock_hz *= 2U;
  }

  if ((timer_clock_hz < 1000000UL) ||
      ((timer_clock_hz % 1000000UL) != 0U))
  {
    Error_Handler();
  }

  __HAL_RCC_TIM2_CLK_ENABLE();
  TIM2->CR1 = 0U;
  TIM2->PSC = (timer_clock_hz / 1000000UL) - 1UL;
  TIM2->ARR = 0xFFFFFFFFUL;
  TIM2->CNT = 0U;
  TIM2->EGR = TIM_EGR_UG;
  TIM2->SR = 0U;
  TIM2->CR1 = TIM_CR1_CEN;
}

static uint32_t MotionBench_NowUs(void *context)
{
  (void)context;
  return TIM2->CNT;
}

static uint8_t MotionBench_ScheduleLed(void *context, uint8_t action)
{
  (void)context;
  return RobotMotionLed_Schedule(action, TIM2->CNT);
}

static void CZAR_OnFrame(void *context, const CzarRequest *request)
{
  uint32_t rx_timestamp_us = TIM2->CNT;

  (void)context;
  if (request == NULL)
  {
    return;
  }

  /* Retire a completed IN transfer before accepting another stop-and-wait request. */
  if ((czar_tx_state == CZAR_TX_IN_FLIGHT) && (CDC_TxReady() != 0U))
  {
    RobotMotionBench_Complete(&motion_bench);
    czar_tx_state = CZAR_TX_IDLE;
  }

  if ((czar_tx_state != CZAR_TX_IDLE) ||
      (RobotMotionBench_Accept(&motion_bench, request, rx_timestamp_us) == 0U))
  {
    czar_requests_rejected_while_tx_busy++;
    return;
  }

  /* Accept() owns a byte-for-byte copy before the CZAR parser callback returns. */
  czar_pending_rx_us = rx_timestamp_us;
  czar_tx_state = CZAR_TX_PENDING;
}

static void CZAR_TxPump(void)
{
  const CzarRequest *response_request;
  const uint8_t *response_payload;
  uint16_t response_payload_len;
  uint32_t tx_timestamp_us;
  uint8_t result;

  if (czar_tx_state == CZAR_TX_IN_FLIGHT)
  {
    if (CDC_TxReady() == 0U)
    {
      return;
    }

    RobotMotionBench_Complete(&motion_bench);
    czar_tx_state = CZAR_TX_IDLE;
  }

  if (czar_tx_state != CZAR_TX_PENDING)
  {
    return;
  }

  /* Decode and analyze once in main context; never run detector work in USB ISR/callback. */
  if (RobotMotionBench_IsProcessed(&motion_bench) == 0U)
  {
    if (RobotMotionBench_Process(&motion_bench,
                                 MotionBench_NowUs,
                                 MotionBench_ScheduleLed,
                                 NULL) == 0U)
    {
      czar_tx_submit_failures++;
      RobotMotionBench_Complete(&motion_bench);
      czar_tx_state = CZAR_TX_IDLE;
      return;
    }
  }

  if (CDC_TxReady() == 0U)
  {
    return;
  }

  if (RobotMotionBench_GetResponse(&motion_bench,
                                   &response_request,
                                   &response_payload,
                                   &response_payload_len) == 0U)
  {
    czar_tx_submit_failures++;
    RobotMotionBench_Complete(&motion_bench);
    czar_tx_state = CZAR_TX_IDLE;
    return;
  }

  /* Timestamp immediately before CZAR response serialization and USB submission. */
  tx_timestamp_us = TIM2->CNT;
  czar_tx_length = (uint16_t)Czar_BuildResponse(
      czar_tx_buffer,
      sizeof(czar_tx_buffer),
      response_request,
      czar_pending_rx_us,
      tx_timestamp_us,
      response_payload,
      response_payload_len);

  if (czar_tx_length == 0U)
  {
    czar_tx_submit_failures++;
    RobotMotionBench_Complete(&motion_bench);
    czar_tx_state = CZAR_TX_IDLE;
    return;
  }

  result = CDC_Transmit_FS(czar_tx_buffer, czar_tx_length);
  if (result == USBD_OK)
  {
    czar_tx_state = CZAR_TX_IN_FLIGHT;
  }
  else if (result != USBD_BUSY)
  {
    /* Keep the immutable response pending and retry later; RX remains active. */
    czar_tx_submit_failures++;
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
  CzarParser_Init(&czar_parser);
  RobotMotionBench_Init(&motion_bench);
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
  CZAR_TIM2_Init();
  RobotMotionLed_Init();
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 2 */

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* Advance LED pulse timing without blocking the USB service loop. */
    RobotMotionLed_Service(TIM2->CNT);

    /* Retire a completed IN transfer and service any pending application response. */
    CZAR_TxPump();

    /*
     * Overflow means stream discontinuity: flush ambiguous bytes and discard
     * the parser's partial candidate before feeding post-overflow data.
     */
    if (CDC_TakeRxOverflow() != 0U)
    {
      CzarParser_NotifyDiscontinuity(&czar_parser);
    }

    /* RX parsing continues independently of the asynchronous IN transfer. */
    {
      uint16_t rx_length = CDC_Read(czar_rx_chunk, sizeof(czar_rx_chunk));
      if (rx_length > 0U)
      {
        CzarParser_Feed(&czar_parser,
                        czar_rx_chunk,
                        rx_length,
                        CZAR_OnFrame,
                        NULL);
      }
    }

    /* Submit or retry a pending response without blocking RX. */
    CZAR_TxPump();
    RobotMotionLed_Service(TIM2->CNT);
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
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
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
