/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c (Slave)
  * @brief          : STM32F1 Slave - Nextion (USART1) + Modbus RTU RS485 Auto (USART2)
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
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
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart1_rx;

/* USER CODE BEGIN PV */
#define SLAVE_ID         2      // C? d?nh ID c?a bo Slave n�y l� 3
#define RX_BUFFER_SIZE   64
#define HOLDING_REG_SIZE 4      // S? lu?ng thanh ghi d? li?u c?m bi?n c?a Slave 3

uint16_t sensorData[HOLDING_REG_SIZE] = {444, 333, 222, 111}; // V� d? 4 gi� tr? c?m bi?n

SensorData_t cam_bien = {0}; // Khởi tạo tất cả các giá trị ban đầu bằng 0
// Bi?n ph?c v? Modbus RTU tr�n USART2 (DMA + IDLE)
uint8_t rxBuffer[RX_BUFFER_SIZE];
uint8_t modbusFrame[RX_BUFFER_SIZE];
volatile uint16_t frameLength = 0;
volatile uint8_t isFrameReceived = 0;

// Bi?n ph?c v? m�n h�nh Nextion tr�n USART1 (Ng?t t?ng byte)
uint8_t s_nxt_byte = 0;
uint8_t s_nxt_frame[9];
uint8_t s_nxt_pos = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
uint16_t Modbus_CRC16(const uint8_t *buf, uint16_t len);
void RS485_SendData(uint8_t *pData, uint16_t Size);
void RS485_StartReceive(void);
void Slave3_CheckAndReply(uint8_t *frame, uint16_t len);
static void Slave_ParseNextionByte(uint8_t b);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

uint16_t Modbus_CRC16(const uint8_t *buf, uint16_t len)
{
    uint16_t crc = 0xFFFF;
    for (uint16_t pos = 0; pos < len; pos++)
    {
        crc ^= (uint16_t)buf[pos];
        for (uint8_t i = 8; i != 0; i--)
        {
            if ((crc & 0x0001) != 0)
            {
                crc >>= 1;
                crc ^= 0xA001;
            }
            else
            {
                crc >>= 1;
            }
        }
    }
    return crc;
}

/**
 * @brief  Gửi phản hồi Modbus qua USART1 (PA9/PA10)
 */
void RS485_SendData(uint8_t *pData, uint16_t Size)
{
    HAL_UART_Transmit(&huart1, pData, Size, 100);
    HAL_Delay(2); // Chờ module RS485 tự động chuyển về chế độ Thu (RX)
}

/**
 * @brief  Khởi động nhận Modbus trên USART1 bằng DMA + Ngắt IDLE
 */
void RS485_StartReceive(void)
{
    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rxBuffer, RX_BUFFER_SIZE);
    __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);
}

/**
 * @brief  Giải mã gói 9 byte từ Nextion (USART2) lưu vào sensorData[0]
 */
static void Slave_ParseNextionByte(uint8_t b)
{
    if (s_nxt_pos == 0)
    {
        if (b == 0x5A) s_nxt_frame[s_nxt_pos++] = b;
    }
    else if (s_nxt_pos == 1)
    {
        if (b == 0xA5) s_nxt_frame[s_nxt_pos++] = b;
        else s_nxt_pos = 0;
    }
    else
    {
        s_nxt_frame[s_nxt_pos++] = b;
        if (s_nxt_pos == 9)
        {
            if (s_nxt_frame[6] == 0xFF && s_nxt_frame[7] == 0xFF && s_nxt_frame[8] == 0xFF)
            {
                uint32_t val = (uint32_t)s_nxt_frame[2]
                             | ((uint32_t)s_nxt_frame[3] << 8)
                             | ((uint32_t)s_nxt_frame[4] << 16)
                             | ((uint32_t)s_nxt_frame[5] << 24);
                if (val > 65535U) val = 65535U;
                sensorData[0] = (uint16_t)val; 
            }
            s_nxt_pos = 0;
        }
    }
}

/**
 * @brief  Kiểm tra đúng Master gọi SLAVE_ID (3) thì phản hồi dữ liệu
 */
void Slave_CheckAndReply(uint8_t *frame, uint16_t len)
{
    if (len < 8 || frame[0] != SLAVE_ID)
    {
        return; 
    }

    uint16_t receivedCRC = frame[len - 2] | (frame[len - 1] << 8);
    uint16_t calcCRC = Modbus_CRC16(frame, len - 2);
    if (receivedCRC != calcCRC)
    {
        return; 
    }

    uint8_t funcCode = frame[1];
    uint16_t startAddr = (frame[2] << 8) | frame[3];
    uint16_t numRegs = (frame[4] << 8) | frame[5];

    if (funcCode == 0x03 && (startAddr + numRegs) <= HOLDING_REG_SIZE)
    {
        uint8_t txFrame[32];
        uint8_t byteCount = numRegs * 2;

        txFrame[0] = SLAVE_ID;
        txFrame[1] = 0x03;
        txFrame[2] = byteCount;

        for (uint16_t i = 0; i < numRegs; i++)
        {
            uint16_t val = sensorData[startAddr + i];
            txFrame[3 + i * 2] = (val >> 8) & 0xFF;
            txFrame[4 + i * 2] = val & 0xFF;
        }

        uint16_t txCRC = Modbus_CRC16(txFrame, 3 + byteCount);
        txFrame[3 + byteCount] = txCRC & 0xFF;
        txFrame[4 + byteCount] = (txCRC >> 8) & 0xFF;

        RS485_SendData(txFrame, 5 + byteCount);
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
    }
}

/* Ngắt nhận 1 byte cho Nextion trên USART2 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        Slave_ParseNextionByte(s_nxt_byte);
        HAL_UART_Receive_IT(&huart2, &s_nxt_byte, 1);
    }
}

/* Ngắt DMA + IDLE nhận Modbus trên USART1 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->Instance == USART1)
    {
        if (!(Size == 1 && rxBuffer[0] == 0x00))
        {
            if (isFrameReceived == 0 && Size > 0)
            {
                memcpy(modbusFrame, rxBuffer, Size);
                frameLength = Size;
                isFrameReceived = 1;
            }
        }
        RS485_StartReceive();
    }
}

/* Khôi phục lỗi cho cả 2 cổng UART */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        s_nxt_pos = 0;
        HAL_UART_Receive_IT(&huart2, &s_nxt_byte, 1);
    }
    else if (huart->Instance == USART1)
    {
        __HAL_UART_CLEAR_PEFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);
        __HAL_UART_CLEAR_NEFLAG(huart);
        __HAL_UART_CLEAR_OREFLAG(huart);

        HAL_UART_DMAStop(huart);
        RS485_StartReceive();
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
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
	RS485_StartReceive();                         // Lắng nghe Modbus Master trên USART1 (PA9/PA10)
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
		if (isFrameReceived == 1)
      {
          Slave_CheckAndReply(modbusFrame, frameLength);
          isFrameReceived = 0;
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
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel5_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel5_IRQn);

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
