/* USER CODE BEGIN Header */
/**
  * File Name          : freertos.c
  * Description        : SERVO NARROW RANGE [60-70]
  * Pinout             : PF9 (Servo), PA15 (Button)
  * Logic              : 
  * 1. Start: Physical 60
  * 2. Range: Physical 60 -> 70 (Logical 0 -> 10)
  */
/* USER CODE END Header */

#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"
#include "stdio.h"
#include "string.h"

// ==========================================
// 修改后的范围参数
// ==========================================
#define PHYS_BASE_ANGLE    60  // 物理起始角 (基准点)
#define LOGICAL_MAX_ANGLE  10  // 最大逻辑行程 (70 - 60 = 10度)
#define STEP_DEG           2   // 每次按键增加 2度

// 句柄
TIM_HandleTypeDef htim14_servo;

osThreadId_t ServoTaskHandle;
const osThreadAttr_t ServoTask_attributes = {
  .name = "ServoTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

void StartServoTask(void *argument);
void MX_FREERTOS_Init(void);

// === 1. 初始化舵机 (PF9 / TIM14) ===
void Servo_TIM14_Init(void) {
    __HAL_RCC_TIM14_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();

    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = GPIO_PIN_9;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF9_TIM14;
    HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

    htim14_servo.Instance = TIM14;
    htim14_servo.Init.Prescaler = 83; 
    htim14_servo.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim14_servo.Init.Period = 19999; 
    htim14_servo.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim14_servo.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    HAL_TIM_Base_Init(&htim14_servo);

    TIM_OC_InitTypeDef sConfigOC = {0};
    sConfigOC.OCMode = TIM_OCMODE_PWM1;
    sConfigOC.Pulse = 1500; 
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
    HAL_TIM_PWM_ConfigChannel(&htim14_servo, &sConfigOC, TIM_CHANNEL_1);
    
    HAL_TIM_PWM_Start(&htim14_servo, TIM_CHANNEL_1);
}

// === 2. 初始化按钮 (PA15) ===
void Button_PA15_Init(void) {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = GPIO_PIN_15;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT; 
    GPIO_InitStruct.Pull = GPIO_PULLUP; 
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}

// === 3. 物理角度执行函数 ===
void Servo_SetPhysicalAngle(int angle) {
    if (angle < 0) angle = 0;
    if (angle > 180) angle = 180;
    int pulse = 500 + (angle * 2000 / 180);
    __HAL_TIM_SET_COMPARE(&htim14_servo, TIM_CHANNEL_1, pulse);
}

void MX_FREERTOS_Init(void) {
  ServoTaskHandle = osThreadNew(StartServoTask, NULL, &ServoTask_attributes);
}

void StartServoTask(void *argument)
{
  Servo_TIM14_Init();
  Button_PA15_Init();
  char msg[64];
  
  // === 阶段一：直接定位到基准点 60度 ===
  int current_logical = 0; 
  int current_physical = PHYS_BASE_ANGLE + current_logical; 
  
  Servo_SetPhysicalAngle(current_physical);
  
  sprintf(msg, "=== System Start ===\r\nPos: Baseline (Phys %d)\r\n", current_physical);
  HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);

  for(;;)
  {
      if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15) == GPIO_PIN_RESET) {
          osDelay(20); 
          if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15) == GPIO_PIN_RESET) {
              
              current_logical += STEP_DEG;
              
              // 限制在逻辑 10 度 (即物理 70 度)
              if (current_logical > LOGICAL_MAX_ANGLE) {
                  current_logical = LOGICAL_MAX_ANGLE;
                  sprintf(msg, "!! Max Limit (Logical 10 / Phys 70) !!\r\n");
                  HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 10);
              } else {
                  current_physical = PHYS_BASE_ANGLE + current_logical;
                  Servo_SetPhysicalAngle(current_physical);
                  
                  sprintf(msg, "L: %d deg | P: %d deg\r\n", current_logical, current_physical);
                  HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 10);
              }
              
              while (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15) == GPIO_PIN_RESET) {
                  osDelay(10);
              }
          }
      }
      osDelay(10); 
  }
}

// 占位
void StartSensorTask(void *argument) { for(;;) osDelay(1000); }
void StartChassisTask(void *argument) { for(;;) osDelay(1000); } 
void StartLogicTask(void *argument) { for(;;) osDelay(1000); }