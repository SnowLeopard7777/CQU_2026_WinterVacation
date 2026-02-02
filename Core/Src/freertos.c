/* USER CODE BEGIN Header */
/**
  * File Name          : freertos.c
  * Description        : SERVO STEPPER TOOL
  * Servo Pin          : PF9 (TIM14_CH1)
  * Button Pin         : PA15 (Active Low, connects to GND)
  * Logic              : Start at 0, +5 deg per press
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

// === 1. 初始化舵机 (PF9) ===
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
    sConfigOC.Pulse = 500; // 默认0度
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
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT; // 输入模式
    GPIO_InitStruct.Pull = GPIO_PULLUP;     // 上拉 (默认高电平，按下变低)
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}

// 设置角度
void Servo_SetAngle(int angle) {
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
  
  // 1. 上电先归零 (顺时针到底)
  int current_angle = 0;
  Servo_SetAngle(current_angle);
  
  char msg[64];
  sprintf(msg, "System Ready. Angle: %d\r\n", current_angle);
  HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);

  for(;;)
  {
      // 2. 检测按钮是否按下 (低电平有效)
      if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15) == GPIO_PIN_RESET) {
          
          osDelay(20); // 消抖 (去毛刺)
          
          // 再次确认是否真的按下了
          if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15) == GPIO_PIN_RESET) {
              
              // 3. 增加角度
              current_angle += 5;
              if (current_angle > 180) current_angle = 180; // 限制最大值
              
              // 执行
              Servo_SetAngle(current_angle);
              
              // 打印当前状态
              sprintf(msg, "Button Pressed! Angle: %d\r\n", current_angle);
              HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 10);
              
              // 4. 等待按钮松开 (死循环等待)
              // 只要手没松开，就卡在这里，防止一下加好几度
              while (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15) == GPIO_PIN_RESET) {
                  osDelay(10);
              }
          }
      }
      
      osDelay(10); // 循环扫描间隔
  }
}

// 占位
void StartSensorTask(void *argument) { for(;;) osDelay(1000); }
void StartChassisTask(void *argument) { for(;;) osDelay(1000); } 
void StartLogicTask(void *argument) { for(;;) osDelay(1000); }