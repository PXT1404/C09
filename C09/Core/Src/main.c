/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c (Master)
  * @brief          : STM32F1 Master - Nextion (USART1) + Modbus RTU RS485 Auto (USART2)
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "a_press.h"
#include "a_press.c"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
    float nhiet_do;       // VD: 28.5 (°C)
    float do_am;          // VD: 65.2 (%)
    float ap_suat;        // VD: 1013.25 (hPa)
    float cuong_do_uv;    // VD: 5.4 (chỉ số UV) hoặc dùng uint16_t nếu đọc ADC thô
    uint8_t cong_tac_gio; // Trạng thái 0 hoặc 1 (Tắt/Bật)
} SensorData_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
volatile uint8_t g_req_from_nextion = 0;
volatile uint8_t g_slave_resp_ready = 0;

static uint8_t  s_nxt_byte;
static uint8_t  s_nxt_buf[16];
static uint8_t  s_nxt_idx = 0;

static uint8_t  s_mb_byte;
static uint8_t  s_mb_rx_buf[32];
static uint16_t s_mb_rx_idx = 0;
static uint32_t s_mb_last_tick = 0;

SensorData_t cam_bien = {0};
A_Press_State_t press_state; // Bien luu trang thaia bo loc EMA
A_Press_Result_t press_result; // Bien luu day du raw, Volt, Pa
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_ADC1_Init(void);
/* USER CODE BEGIN PFP */
uint16_t Modbus_CRC16(const uint8_t *buf, uint16_t len);
void Master_UART_InitRx(void);
void Master_Nextion_SetNumber(uint16_t val);
void Master_SendModbusRead(uint8_t slave_id, uint16_t reg_addr, uint16_t reg_cnt);
void Master_ProcessModbusFrame(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
uint16_t Modbus_CRC16(const uint8_t *buf, uint16_t len) {
    uint16_t crc = 0xFFFF;
    for (uint16_t pos = 0; pos < len; pos++) {
        crc ^= (uint16_t)buf[pos];
        for (int i = 8; i != 0; i--) {
            if ((crc & 0x0001) != 0) {
                crc >>= 1;
                crc ^= 0xA001;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

// Module TTL-to-RS485 tự động chuyển hướng TX/RX: chờ truyền xong bit cuối bằng UART_FLAG_TC
static void RS485_SendFrame(UART_HandleTypeDef *huart, const uint8_t *buf, uint16_t len) {
    HAL_UART_Transmit(huart, (uint8_t *)buf, len, 100);
    while (__HAL_UART_GET_FLAG(huart, UART_FLAG_TC) == RESET) {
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
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_ADC1_Init();
  /* USER CODE BEGIN 2 */
	// Hieu chuan ADC1 truoc khi doc ket qua chinh xac 
	HAL_ADCEx_Calibration_Start(&hadc1);
	
	// Reset trang thai bo loc EMA ve ban dau
	A_Press_Init(&press_state);
	
  Master_UART_InitRx();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    // Bat dau chuyen doi ADC1
		HAL_ADC_Start(&hadc1);
		
		// Cho chuyen doi xong (timeout 10ms)
		if(HAL_ADC_PollForConversion(&hadc1,10) == HAL_OK) {
			uint16_t raw_adc = (uint16_t)HAL_ADC_GetValue(&hadc1);
			
			// Tinh ap suat: Volt + Pa(co loc nhieu)
			press_result = A_Press_Calculate(&press_state, raw_adc);
			
			// Gan ket qua Ap suat vao typestuct
			cam_bien.ap_suat = press_result.pa_filtered;
			
		} else {
			cam_bien.ap_suat = 0;
		}
		HAL_ADC_Stop(&hadc1);
		
		cam_bien.cong_tac_gio = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0);
		
		HAL_Delay(100);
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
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
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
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

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_55CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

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
  huart1.Init.BaudRate = 9600;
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
  huart2.Init.BaudRate = 9600;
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
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : cong_tac_gio_Pin */
  GPIO_InitStruct.Pin = cong_tac_gio_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(cong_tac_gio_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void Master_UART_InitRx(void) {
    HAL_UART_Receive_IT(&huart1, &s_nxt_byte, 1);
    HAL_UART_Receive_IT(&huart2, &s_mb_byte, 1);
}

void Master_Nextion_SetNumber(uint16_t val) {
    char cmd[32];
    int len = snprintf(cmd, sizeof(cmd), "n0.val=%u", val);
    uint8_t end_ff[3] = {0xFF, 0xFF, 0xFF};
    HAL_UART_Transmit(&huart1, (uint8_t *)cmd, (uint16_t)len, 100);
    HAL_UART_Transmit(&huart1, end_ff, 3, 100);
}

void Master_SendModbusRead(uint8_t slave_id, uint16_t reg_addr, uint16_t reg_cnt) {
    uint8_t tx[8];
    tx[0] = slave_id;
    tx[1] = 0x03;
    tx[2] = (uint8_t)(reg_addr >> 8);
    tx[3] = (uint8_t)(reg_addr & 0xFF);
    tx[4] = (uint8_t)(reg_cnt >> 8);
    tx[5] = (uint8_t)(reg_cnt & 0xFF);

    uint16_t crc = Modbus_CRC16(tx, 6);
    tx[6] = (uint8_t)(crc & 0xFF);
    tx[7] = (uint8_t)(crc >> 8);

    RS485_SendFrame(&huart2, tx, 8);
}

void Master_ProcessModbusFrame(void) {
    uint16_t len = s_mb_rx_idx;
    s_mb_rx_idx = 0;

    if (len < 7) return;
    if (s_mb_rx_buf[0] != 0x01 || s_mb_rx_buf[1] != 0x03 || s_mb_rx_buf[2] != 0x02) return;

    uint16_t crc_calc = Modbus_CRC16(s_mb_rx_buf, 5);
    uint16_t crc_recv = (uint16_t)s_mb_rx_buf[5] | ((uint16_t)s_mb_rx_buf[6] << 8);
    if (crc_calc != crc_recv) return;

    uint16_t value = ((uint16_t)s_mb_rx_buf[3] << 8) | (uint16_t)s_mb_rx_buf[4];
    Master_Nextion_SetNumber(value);
}

static void Master_ParseNextionByte(uint8_t b) {
    if (s_nxt_idx < sizeof(s_nxt_buf)) {
        s_nxt_buf[s_nxt_idx++] = b;
    } else {
        s_nxt_idx = 0;
    }

    // Khung yêu cầu từ nút b0: 5A A5 01 01 FF FF FF
    if (s_nxt_idx >= 7 &&
        s_nxt_buf[s_nxt_idx - 7] == 0x5A &&
        s_nxt_buf[s_nxt_idx - 6] == 0xA5 &&
        s_nxt_buf[s_nxt_idx - 5] == 0x01 &&
        s_nxt_buf[s_nxt_idx - 4] == 0x01 &&
        s_nxt_buf[s_nxt_idx - 3] == 0xFF &&
        s_nxt_buf[s_nxt_idx - 2] == 0xFF &&
        s_nxt_buf[s_nxt_idx - 1] == 0xFF) {
        g_req_from_nextion = 1;
        s_nxt_idx = 0;
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART1) {
        Master_ParseNextionByte(s_nxt_byte);
        HAL_UART_Receive_IT(&huart1, &s_nxt_byte, 1);
    } else if (huart->Instance == USART2) {
        if (s_mb_rx_idx < sizeof(s_mb_rx_buf)) {
            s_mb_rx_buf[s_mb_rx_idx++] = s_mb_byte;
        }
        s_mb_last_tick = HAL_GetTick();
        if (s_mb_rx_idx >= 7) {
            g_slave_resp_ready = 1;
        }
        HAL_UART_Receive_IT(&huart2, &s_mb_byte, 1);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART1) {
        HAL_UART_Receive_IT(&huart1, &s_nxt_byte, 1);
    } else if (huart->Instance == USART2) {
        s_mb_rx_idx = 0;
        HAL_UART_Receive_IT(&huart2, &s_mb_byte, 1);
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
