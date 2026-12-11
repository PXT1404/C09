/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c (Slave)
  * @brief          : STM32F1 Slave - Nextion (USART1) + Modbus RTU RS485 Auto (USART2)
  ******************************************************************************
  */
/* USER CODE END Header */
#include "main.h"

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
volatile uint16_t g_slave_n0_value = 0;
volatile uint8_t  g_mb_req_ready = 0;

static uint8_t  s_nxt_byte;
static uint8_t  s_nxt_frame[9];
static uint8_t  s_nxt_pos = 0;

static uint8_t  s_mb_byte;
static uint8_t  s_mb_rx_buf[32];
static uint16_t s_mb_rx_idx = 0;
static uint32_t s_mb_last_tick = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
uint16_t Modbus_CRC16(const uint8_t *buf, uint16_t len);
void Slave_UART_InitRx(void);
void Slave_ProcessModbusRequest(void);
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

static void RS485_SendFrame(UART_HandleTypeDef *huart, const uint8_t *buf, uint16_t len) {
    HAL_UART_Transmit(huart, (uint8_t *)buf, len, 100);
    while (__HAL_UART_GET_FLAG(huart, UART_FLAG_TC) == RESET) {
    }
}
/* USER CODE END 0 */

int main(void)
{
  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();

  /* USER CODE BEGIN 2 */
  Slave_UART_InitRx();
  /* USER CODE END 2 */

  /* USER CODE BEGIN WHILE */
  while (1)
  {
    if (g_mb_req_ready) {
        g_mb_req_ready = 0;
        Slave_ProcessModbusRequest();
    }

    if (s_mb_rx_idx > 0 && (HAL_GetTick() - s_mb_last_tick) > 50U) {
        s_mb_rx_idx = 0;
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI_DIV2;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL16;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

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

static void MX_USART1_UART_Init(void)
{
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
}

static void MX_USART2_UART_Init(void)
{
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
}

static void MX_GPIO_Init(void)
{
  __HAL_RCC_GPIOA_CLK_ENABLE();
}

/* USER CODE BEGIN 4 */
void Slave_UART_InitRx(void) {
    HAL_UART_Receive_IT(&huart1, &s_nxt_byte, 1);
    HAL_UART_Receive_IT(&huart2, &s_mb_byte, 1);
}

// Parse khung 9 byte: 5A A5 + 4 byte Little-Endian + FF FF FF
static void Slave_ParseNextionByte(uint8_t b) {
    if (s_nxt_pos == 0) {
        if (b == 0x5A) s_nxt_frame[s_nxt_pos++] = b;
    } else if (s_nxt_pos == 1) {
        if (b == 0xA5) s_nxt_frame[s_nxt_pos++] = b;
        else s_nxt_pos = 0;
    } else {
        s_nxt_frame[s_nxt_pos++] = b;
        if (s_nxt_pos == 9) {
            if (s_nxt_frame[6] == 0xFF &&
                s_nxt_frame[7] == 0xFF &&
                s_nxt_frame[8] == 0xFF) {
                uint32_t val = (uint32_t)s_nxt_frame[2]
                             | ((uint32_t)s_nxt_frame[3] << 8)
                             | ((uint32_t)s_nxt_frame[4] << 16)
                             | ((uint32_t)s_nxt_frame[5] << 24);
                if (val > 65535U) val = 65535U;
                g_slave_n0_value = (uint16_t)val;
            }
            s_nxt_pos = 0;
        }
    }
}

void Slave_ProcessModbusRequest(void) {
    uint16_t len = s_mb_rx_idx;
    s_mb_rx_idx = 0;

    if (len < 8) return;
    if (s_mb_rx_buf[0] != 0x01 || s_mb_rx_buf[1] != 0x03) return;

    uint16_t crc_calc = Modbus_CRC16(s_mb_rx_buf, 6);
    uint16_t crc_recv = (uint16_t)s_mb_rx_buf[6] | ((uint16_t)s_mb_rx_buf[7] << 8);
    if (crc_calc != crc_recv) return;

    uint16_t reg_addr = ((uint16_t)s_mb_rx_buf[2] << 8) | s_mb_rx_buf[3];
    uint16_t reg_cnt  = ((uint16_t)s_mb_rx_buf[4] << 8) | s_mb_rx_buf[5];

    if (reg_addr == 0x0000 && reg_cnt == 0x0001) {
        uint16_t v = g_slave_n0_value;
        uint8_t resp[7];
        resp[0] = 0x01;
        resp[1] = 0x03;
        resp[2] = 0x02;
        resp[3] = (uint8_t)(v >> 8);
        resp[4] = (uint8_t)(v & 0xFF);

        uint16_t resp_crc = Modbus_CRC16(resp, 5);
        resp[5] = (uint8_t)(resp_crc & 0xFF);
        resp[6] = (uint8_t)(resp_crc >> 8);

        RS485_SendFrame(&huart2, resp, 7);
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART1) {
        Slave_ParseNextionByte(s_nxt_byte);
        HAL_UART_Receive_IT(&huart1, &s_nxt_byte, 1);
    } else if (huart->Instance == USART2) {
        if (s_mb_rx_idx < sizeof(s_mb_rx_buf)) {
            s_mb_rx_buf[s_mb_rx_idx++] = s_mb_byte;
        }
        s_mb_last_tick = HAL_GetTick();
        if (s_mb_rx_idx >= 8) {
            g_mb_req_ready = 1;
        }
        HAL_UART_Receive_IT(&huart2, &s_mb_byte, 1);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART1) {
        s_nxt_pos = 0;
        HAL_UART_Receive_IT(&huart1, &s_nxt_byte, 1);
    } else if (huart->Instance == USART2) {
        s_mb_rx_idx = 0;
        HAL_UART_Receive_IT(&huart2, &s_mb_byte, 1);
    }
}
/* USER CODE END 4 */

void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}