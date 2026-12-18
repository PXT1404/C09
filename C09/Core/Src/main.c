/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c (Slave ID 1)
  * @brief          : STM32F1 Slave - Doc cam bien (ADC1/GPIO) + Modbus RTU (USART1)
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include "a_press.h"
#include "modbus_crc.h"
#include "Lefoo.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
    float nhiet_do;       // VD: 28.5 (°C)
    float do_am;          // VD: 65.2 (%)
    float ap_suat;        // VD: -100.0 đến +100.0 (Pa)
    float cuong_do_uv;    // VD: 5.4 (chỉ số UV)
    uint8_t cong_tac_gio; // Trạng thái 0 hoặc 1 (Tắt/Bật)
} SensorData_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define SLAVE_ID          1
#define RX_BUFFER_SIZE    64
#define HOLDING_REG_SIZE  5   // 0: nhiet_do, 1: do_am, 2: ap_suat, 3: uv, 4: cong_tac_gio
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart1_rx;

/* USER CODE BEGIN PV */
SensorData_t cam_bien = {0};
A_Press_State_t press_state;
A_Press_Result_t press_result;

/* Mảng thanh ghi Holding Register phục vụ Modbus hàm 0x03 */
uint16_t sensorData[HOLDING_REG_SIZE] = {0};

/* Biến phục vụ nhận Modbus RTU trên USART1 (DMA + IDLE) */
uint8_t rxBuffer[RX_BUFFER_SIZE];
uint8_t modbusFrame[RX_BUFFER_SIZE];
volatile uint16_t frameLength = 0;
volatile uint8_t isFrameReceived = 0;

/* Biến thời gian đọc cảm biến không làm treo vòng lặp (thay cho HAL_Delay) */
uint32_t last_sensor_tick = 0;
uint32_t last_lefoo_tick = 0;

Lefoo_State_t lefoo_state;     
Lefoo_Result_t lefoo_result;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_ADC1_Init(void);
/* USER CODE BEGIN PFP */
static void RS485_SendFrame(UART_HandleTypeDef *huart, const uint8_t *buf, uint16_t len);
void RS485_StartReceive(void);
void Slave_UpdateModbusRegisters(void);
void Slave_CheckAndReply(uint8_t *frame, uint16_t len);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* Module TTL-to-RS485 tự động chuyển hướng TX/RX: chờ truyền xong bit cuối bằng UART_FLAG_TC */
static void RS485_SendFrame(UART_HandleTypeDef *huart, const uint8_t *buf, uint16_t len)
{
    HAL_UART_Transmit(huart, (uint8_t *)buf, len, 100);
    while (__HAL_UART_GET_FLAG(huart, UART_FLAG_TC) == RESET)
    {
    }
}

/* Khởi động nhận Modbus trên USART1 bằng DMA + Ngắt IDLE */
void RS485_StartReceive(void)
{
    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rxBuffer, RX_BUFFER_SIZE);
    __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);
}

/* Đóng gói dữ liệu từ struct cam_bien sang mảng 16-bit sensorData[] để gửi qua Modbus */
void Slave_UpdateModbusRegisters(void)
{
    sensorData[0] = (uint16_t)((int16_t)(cam_bien.nhiet_do * 10.0f));     // Thanh ghi 0x0000
    sensorData[1] = (uint16_t)((int16_t)(cam_bien.do_am * 10.0f));        // Thanh ghi 0x0001
    sensorData[2] = (uint16_t)((int16_t)(cam_bien.ap_suat * 10.0f));      // Thanh ghi 0x0002 (hỗ trợ số âm)
    sensorData[3] = (uint16_t)((int16_t)(cam_bien.cuong_do_uv * 10.0f));  // Thanh ghi 0x0003
    sensorData[4] = (uint16_t)cam_bien.cong_tac_gio;                      // Thanh ghi 0x0004 (0 hoặc 1)
}

/* Kiểm tra đúng Master gọi SLAVE_ID thì phản hồi dữ liệu */
void Slave_CheckAndReply(uint8_t *frame, uint16_t len)
{
    if (len < 8U || frame[0] != SLAVE_ID)
    {
        return;
    }

    if (Modbus_CRC16_Check(frame, len) == 0U)
    {
        return;
    }

    uint8_t funcCode = frame[1];
    uint16_t startAddr = ((uint16_t)frame[2] << 8U) | frame[3];
    uint16_t numRegs = ((uint16_t)frame[4] << 8U) | frame[5];

    if (funcCode == 0x03U && (startAddr + numRegs) <= HOLDING_REG_SIZE)
    {
        uint8_t txFrame[32];
        uint8_t byteCount = (uint8_t)(numRegs * 2U);

        txFrame[0] = SLAVE_ID;
        txFrame[1] = 0x03U;
        txFrame[2] = byteCount;

        for (uint16_t i = 0U; i < numRegs; i++)
        {
            uint16_t val = sensorData[startAddr + i];
            txFrame[3U + i * 2U] = (uint8_t)((val >> 8U) & 0xFFU);
            txFrame[4U + i * 2U] = (uint8_t)(val & 0xFFU);
        }

        uint16_t txCRC = Modbus_CRC16(txFrame, (uint16_t)(3U + byteCount));
        txFrame[3U + byteCount] = (uint8_t)(txCRC & 0xFFU);
        txFrame[4U + byteCount] = (uint8_t)((txCRC >> 8U) & 0xFFU);

        RS485_SendFrame(&huart1, txFrame, (uint16_t)(5U + byteCount));
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13); // Nháy LED báo đã phản hồi
    }
}

/* Ngắt DMA + IDLE nhận Modbus trên USART1 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->Instance == USART1)
    {
        if (!(Size == 1U && rxBuffer[0] == 0x00U))
        {
            if (isFrameReceived == 0U && Size > 0U)
            {
                memcpy(modbusFrame, rxBuffer, Size);
                frameLength = Size;
                isFrameReceived = 1U;
            }
        }
        RS485_StartReceive();
    }
}

/* Khôi phục lỗi cho cổng USART1 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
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
  MX_ADC1_Init();
  /* USER CODE BEGIN 2 */
  /* Hiệu chuẩn ADC1 để đọc chính xác hơn */
  HAL_ADCEx_Calibration_Start(&hadc1);

  /* Khởi tạo bộ lọc EMA cho cảm biến áp suất */
  A_Press_Init(&press_state);
	
	Lefoo_Init(&lefoo_state);

  /* Bắt đầu lắng nghe Modbus từ Master trên USART1 (PA9/PA10) */
  RS485_StartReceive();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
    
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* 1. Đọc áp suất (PA1) và công tắc gió (PA0) mỗi 100ms */
    if ((HAL_GetTick() - last_sensor_tick) >= 100U)
    {
        last_sensor_tick = HAL_GetTick();

        HAL_ADC_Start(&hadc1);
        if (HAL_ADC_PollForConversion(&hadc1, 10) == HAL_OK)
        {
            uint16_t raw_adc = (uint16_t)HAL_ADC_GetValue(&hadc1);
            press_result = A_Press_Calculate(&press_state, raw_adc);
            cam_bien.ap_suat = press_result.pa_filtered;
        }
        HAL_ADC_Stop(&hadc1);

        cam_bien.cong_tac_gio = (uint8_t)HAL_GPIO_ReadPin(cong_tac_gio_GPIO_Port, cong_tac_gio_Pin);
        Slave_UpdateModbusRegisters();
    }

    /* 2. Đọc cảm biến Lefoo LFH10 mỗi 1000ms */
    if ((HAL_GetTick() - last_lefoo_tick) >= 1000U)
    {
        last_lefoo_tick = HAL_GetTick();

        lefoo_result = Lefoo_Read(&huart2, &lefoo_state);
        if (lefoo_result.read_status == 1U)
        {
            cam_bien.nhiet_do = lefoo_result.temp_filtered;
            cam_bien.do_am = lefoo_result.humi_filtered;
            Slave_UpdateModbusRegisters();
        }
    }

    /* 3. Kiểm tra và phản hồi ngay khi nhận được khung từ Modbus Poll / Master */
    if (isFrameReceived == 1U)
    {
        Slave_CheckAndReply(modbusFrame, frameLength);
        isFrameReceived = 0U;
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

  /*Configure GPIO pin : cong_tac_gio_Pin */
  GPIO_InitStruct.Pin = cong_tac_gio_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(cong_tac_gio_GPIO_Port, &GPIO_InitStruct);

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
