/* USER CODE BEGIN Header */
/**
  * STM32F407 Gyro Final (Precision & Compile Fix)
  * Fix: Added missing function prototypes for SystemClock_Config and MX_FREERTOS_Init.
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"
#include "i2c.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stdio.h"
#include "string.h"
/* USER CODE END Includes */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MPU6050_ADDR         0xD0 
#define MPU6050_PWR_MGMT_1   0x6B
#define MPU6050_GYRO_ZOUT_H  0x47
/* USER CODE END PD */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
extern I2C_HandleTypeDef hi2c1;
extern UART_HandleTypeDef huart1;

float gyroZ_Offset = 0.0f;
float currentYaw = 0.0f;
char msg_buf[128]; 
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
// ?? 修复点：补全了丢失的系统函数声明 ??
void SystemClock_Config(void);
void MX_FREERTOS_Init(void);  
void UART_Print(char* str);
void Soft_Delay(volatile uint32_t count);
void MPU6050_Init(void);
short MPU6050_Read_Raw_GyroZ(void);

/* USER CODE BEGIN 0 */
// 软件延时 (防死机核心)
void Soft_Delay(volatile uint32_t count) {
    while(count--) __NOP();
}

void UART_Print(char* str) {
    HAL_UART_Transmit(&huart1, (uint8_t*)str, strlen(str), 100);
}

short MPU6050_Read_Raw_GyroZ(void) {
    uint8_t buf[2];
    if (HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, MPU6050_GYRO_ZOUT_H, 1, buf, 2, 20) != HAL_OK) return 0;
    return (short)((buf[0] << 8) | buf[1]);
}

void MPU6050_Init(void) {
    uint8_t data = 0x00;
    // 1. 唤醒
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, MPU6050_PWR_MGMT_1, 1, &data, 1, 100);
    UART_Print("Warming up (2s)...\r\n");
    Soft_Delay(10000000); // 预热

    // 2. 校准
    UART_Print("Calibrating... DO NOT MOVE!\r\n");
    long sum = 0;
    for(int i=0; i<2000; i++) {
        sum += MPU6050_Read_Raw_GyroZ();
        Soft_Delay(2000); 
    }
    gyroZ_Offset = sum / 2000.0f;
    
    sprintf(msg_buf, "SUCCESS: Offset = %.2f\r\n", gyroZ_Offset);
    UART_Print(msg_buf);
}
/* USER CODE END 0 */

int main(void)
{
  HAL_Init();
  SystemClock_Config(); // 修复后，这里不会再报错了
  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_I2C1_Init();

  /* USER CODE BEGIN 2 */
  UART_Print("\r\n=== ROBUST GYRO START ===\r\n");
  
  MPU6050_Init();
  
  UART_Print("Start rotating...\r\n");
  
  // --- 关键参数: 时间积分系数 ---
  // 如果转90度显示不准，微调这个 dt 值
  float dt = 0.007f; 
  int print_counter = 0;

  while (1)
  {
      // 1. 读取
      short rawZ = MPU6050_Read_Raw_GyroZ();
      // 2. 转换 (减去刚才算出的 1977)
      float gyroZ_dps = (rawZ - gyroZ_Offset) / 131.0f;
      
      // 3. 积分 (死区设为 3.0 防止漂移)
      if(gyroZ_dps > 3.0f || gyroZ_dps < -3.0f) {
          currentYaw += gyroZ_dps * dt;
      }

      // 4. 打印 (约每 200ms)
      print_counter++;
      if (print_counter >= 20) {
          sprintf(msg_buf, "Yaw: %.2f | Raw: %d\r\n", currentYaw, rawZ);
          UART_Print(msg_buf);
          print_counter = 0;
      }
      
      // 5. 循环延时 (控制频率)
      Soft_Delay(150000); 
  }
  /* USER CODE END 2 */

  osKernelInitialize();
  MX_FREERTOS_Init(); // 修复后，这里也不会报错了
  osKernelStart();

  while (1) {}
}

// 保留 SystemClock_Config 和 Error_Handler...
void SystemClock_Config(void) {
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4; // 8M晶振
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  HAL_RCC_OscConfig(&RCC_OscInitStruct);
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK|RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;
  HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5);
}
void Error_Handler(void) { __disable_irq(); while (1); }