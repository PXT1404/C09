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
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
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
volatile uint8_t g_req_from_nextion = 0;
volatile uint8_t g_slave_resp_ready = 0;

static uint8_t  s_nxt_byte;
static uint8_t  s_nxt_buf[16];
static uint8_t  s_nxt_idx = 0;

static uint8_t  s_mb_byte;
static uint8_t  s_mb_rx_buf[32];
static uint16_t s_mb_rx_idx = 0;
static uint32_t s_mb_last_tick = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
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
  /* USER CODE BEGIN 2 */
  Master_UART_InitRx();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    if (g_req_from_nextion) {
        g_req_from_nextion = 0;
        s_mb_rx_idx = 0;
        g_slave_resp_ready = 0;
        Master_SendModbusRead(0x01, 0x0000, 0x0001);
    }

    if (g_slave_resp_ready) {
        g_slave_resp_ready = 0;
        Master_ProcessModbusFrame();
    }

    if (s_mb_rx_idx > 0 && (HAL_GetTick() - s_mb_last_tick) > 50U) {
        s_mb_rx_idx = 0;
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
