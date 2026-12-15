/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : STM32F1 - USART1 RX Nextion, USART2 TX Hercules Test
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define NEXTION_FRAME_LEN   7U
#define NEXTION_STR_MAX_LEN 64U
#define HELLO_PERIOD_MS     1000U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
#define MAX_SLAVES      10
#define RX_BUFFER_SIZE  64
#define TX_BUFFER_SIZE  16

uint8_t rxBuffer[RX_BUFFER_SIZE];
uint8_t modbusFrame[RX_BUFFER_SIZE];
volatile uint16_t frameLength = 0;
volatile uint8_t isFrameReceived = 0;

// Cấu trúc lưu trữ dữ liệu và trạng thái kết nối của từng Slave (ID từ 1 đến 10)
typedef struct {
    uint16_t regData[4];     // Lưu tối đa 4 thanh ghi dữ liệu cảm biến từ mỗi Slave
    uint8_t  isOnline;       // 1 = Kết nối tốt, 0 = Mất kết nối (Timeout)
    uint32_t errorCount;     // Đếm số lần lỗi CRC hoặc mất phản hồi
} SlaveNode_t;

SlaveNode_t slaveNodes[MAX_SLAVES + 1]; // Dùng chỉ số từ 1 đến 10 cho trùng với Slave ID
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void RS485_SendData(uint8_t *pData, uint16_t Size);
void RS485_StartReceive(void);
void Process_Modbus_Frame(uint8_t *frame, uint16_t len);
void UART1_Nextion_StartRx(void);
void UART2_SendHello(void);
void UART2_SendText(const char *str);
void Nextion_ParseByte(uint8_t b);
void Nextion_HandleFrame(void);
void Nextion_HandleString(const char *str);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/**
 * @brief  Tính mã kiểm tra lỗi CRC-16 chuẩn Modbus RTU
 */
uint16_t Modbus_CRC16(uint8_t *buf, uint16_t len)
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
    return crc; // Trả về CRC (Byte thấp truyền trước, Byte cao truyền sau)
}

/**
 * @brief  Gửi gói tin qua UART sang module RS485 tự động
 */
void RS485_SendData(uint8_t *pData, uint16_t Size)
{
    HAL_UART_Transmit(&huart1, pData, Size, 100);
    HAL_Delay(2); // Chờ module RS485 tự động xả tụ chuyển về chế độ RX
}

/**
 * @brief  Kích hoạt DMA + Ngắt IDLE để đón gói phản hồi
 */
void RS485_StartReceive(void)
{
    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rxBuffer, RX_BUFFER_SIZE);
    __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);
}

/**
 * @brief  Master gửi lệnh Function 0x03 (Read Holding Registers) tới 1 Slave và chờ phản hồi
 * @param  slaveID: Địa chỉ Slave (1..10)
 * @param  startAddr: Địa chỉ thanh ghi bắt đầu (ví dụ 0x0000)
 * @param  numRegs: Số lượng thanh ghi cần đọc (ví dụ 2)
 * @retval 1 nếu đọc thành công, 0 nếu lỗi Timeout hoặc sai CRC
 */
uint8_t Master_ReadHoldingRegisters(uint8_t slaveID, uint16_t startAddr, uint16_t numRegs)
{
    uint8_t txFrame[8];
    
    // 1. Đóng gói khung lệnh hỏi 8 byte
    txFrame[0] = slaveID;
    txFrame[1] = 0x03;                      // Mã hàm đọc thanh ghi
    txFrame[2] = (startAddr >> 8) & 0xFF;   // Địa chỉ cao
    txFrame[3] = startAddr & 0xFF;          // Địa chỉ thấp
    txFrame[4] = (numRegs >> 8) & 0xFF;     // Số thanh ghi cao
    txFrame[5] = numRegs & 0xFF;            // Số thanh ghi thấp
    
    uint16_t crc = Modbus_CRC16(txFrame, 6);
    txFrame[6] = crc & 0xFF;                // CRC Low byte
    txFrame[7] = (crc >> 8) & 0xFF;         // CRC High byte

    // 2. Xóa cờ nhận cũ và phát lệnh lên bus RS485
    isFrameReceived = 0;
    frameLength = 0;
    RS485_SendData(txFrame, 8);

    // 3. Chờ Slave phản hồi trong tối đa 150ms
    uint32_t startTick = HAL_GetTick();
    while ((isFrameReceived == 0) && ((HAL_GetTick() - startTick) < 150))
    {
        // Chờ ngắt IDLE báo nhận xong gói tin
    }

    // 4. Kiểm tra và giải mã gói phản hồi
    if (isFrameReceived == 1)
    {
        isFrameReceived = 0;
        
        // Độ dài tối thiểu của gói phản hồi 0x03: ID(1) + Func(1) + ByteCount(1) + Data(2*numRegs) + CRC(2)
        uint16_t expectedLen = 5 + (numRegs * 2);
        if (frameLength >= expectedLen && modbusFrame[0] == slaveID && modbusFrame[1] == 0x03)
        {
            // Kiểm tra mã CRC-16 của gói nhận về
            uint16_t receivedCRC = modbusFrame[expectedLen - 2] | (modbusFrame[expectedLen - 1] << 8);
            uint16_t calcCRC = Modbus_CRC16(modbusFrame, expectedLen - 2);

            if (receivedCRC == calcCRC)
            {
                // Giải mã dữ liệu từng thanh ghi 16-bit lưu vào mảng quản lý
                for (uint16_t i = 0; i < numRegs; i++)
                {
                    slaveNodes[slaveID].regData[i] = (modbusFrame[3 + i * 2] << 8) | modbusFrame[4 + i * 2];
                }
                slaveNodes[slaveID].isOnline = 1;
                return 1; // Thành công
            }
        }
    }

    // Nếu quá 150ms không trả lời hoặc sai CRC
    slaveNodes[slaveID].isOnline = 0;
    slaveNodes[slaveID].errorCount++;
    return 0;
}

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
  /* USER CODE BEGIN 2 */
  RS485_StartReceive();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      // Quét lần lượt từ Slave ID = 1 đến Slave ID = 10
      for (uint8_t id = 1; id <= MAX_SLAVES; id++)
      {
          // Đọc 2 thanh ghi đầu tiên (địa chỉ 0 và 1) của mỗi Slave
          uint8_t status = Master_ReadHoldingRegisters(id, 0x0000, 2);

          if (status == 1)
          {
              // Đọc thành công -> Nháy đèn LED PC13 báo hiệu
              HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
          }

          // Khoảng nghỉ 30ms giữa các lần hỏi để bus RS485 ổn định
          HAL_Delay(1000);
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

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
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
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
