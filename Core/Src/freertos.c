/* USER CODE BEGIN Header */
/**
  * File Name          : freertos.c
  * Description        : SERVO TOOL - CCW LIMIT (180 DEG)
  * Target             : SG90 Servo -> 180 Degree (Counter-Clockwise)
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
#include "string.h" // 这一行不能少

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

// === 1. 初始化 TIM14 (PF9) ===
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

// 设置角度函数
void Servo_SetAngle(int angle) {
    if (angle < 0) angle = 0;
    if (angle > 180) angle = 180;
    // 0度=500, 180度=2500
    int pulse = 500 + (angle * 2000 / 180);
    __HAL_TIM_SET_COMPARE(&htim14_servo, TIM_CHANNEL_1, pulse);
}

void MX_FREERTOS_Init(void) {
  ServoTaskHandle = osThreadNew(StartServoTask, NULL, &ServoTask_attributes);
}

void StartServoTask(void *argument)
{
  Servo_TIM14_Init();
  
  // === 逆时针到底模式 ===
  // 目标：180度
  Servo_SetAngle(180);
  
  char msg[64];
  sprintf(msg, "Servo Moving to 180 deg (CCW)...\r\n");
  HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);

  for(;;)
  {
      // 持续锁定在 180 度
      Servo_SetAngle(180);
      osDelay(1000);
  }
}

// 占位
void StartSensorTask(void *argument) { for(;;) osDelay(1000); }
void StartChassisTask(void *argument) { for(;;) osDelay(1000); } 
void StartLogicTask(void *argument) { for(;;) osDelay(1000); }