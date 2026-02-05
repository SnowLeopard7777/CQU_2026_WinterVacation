/* USER CODE BEGIN Header */
/**
  * File Name          : freertos.c
  * Description        : SMALL FIGURE-8 (1m x 0.5m)
  */
/* USER CODE END Header */

#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* USER CODE BEGIN Includes */
#include "tim.h"
#include "usart.h"
#include "gpio.h"
#include "i2c.h"
#include "stdio.h"
#include "string.h"
#include "math.h"
/* USER CODE END Includes */

/* USER CODE BEGIN PM */
// ==========================================
// 1. 参数定义 (目标: 1m x 0.5m)
// ==========================================
// 动力 (适当降低以适应小半径)
#define BASE_PWM            350     

// 角速度 (0.8 rad/s -> 半径约 25cm)
#define TARGET_OMEGA        2.50f   

// MPU6050 地址
#define MPU6050_ADDR        0xD0 
#define PWR_MGMT_1_REG      0x6B
#define GYRO_Z_OUT_H_REG    0x47

// PID 参数 (Kp稍大一点，保证转弯力度)
typedef struct {
    float Kp, Ki, Kd;
    float prev_error, integral, out_limit;
} PID_Config;

PID_Config pid_gyro = {450.0f, 5.0f, 0.0f, 0, 0, 800};

// 机械臂
#define CLAW_OPEN     68
#define CLAW_GRIP     50
#define BIG_HOME      55
#define SMALL_HOME    145

// 全局变量
float gyro_z_offset = 0.0f;
/* USER CODE END PM */

/* USER CODE BEGIN Variables */
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;
extern TIM_HandleTypeDef htim8;
extern I2C_HandleTypeDef hi2c1;

osThreadId_t RobotTaskHandle;
const osThreadAttr_t RobotTask_attributes = {
  .name = "RobotTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* USER CODE END Variables */

/* Private function prototypes -----------------------------------------------*/
void StartRobotTask(void *argument);
void MX_FREERTOS_Init(void); 

/* USER CODE BEGIN PFP */
// ==========================================
// 2. 驱动函数
// ==========================================

void MPU6050_Init(void) {
    uint8_t val = 0;
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, PWR_MGMT_1_REG, 1, &val, 1, 100);
}

float MPU6050_Read_GyroZ(void) {
    uint8_t buf[2];
    int16_t raw_val;
    if (HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, GYRO_Z_OUT_H_REG, 1, buf, 2, 10) == HAL_OK) {
        raw_val = (int16_t)((buf[0] << 8) | buf[1]);
        float gyro_rad = (raw_val / 131.0f) * 0.017453f;
        return gyro_rad - gyro_z_offset; 
    }
    return 0.0f;
}

void Set_Motor_PWM(int pwm_l, int pwm_r) {
    if (pwm_l > 1000) pwm_l = 1000; else if (pwm_l < -1000) pwm_l = -1000;
    if (pwm_r > 1000) pwm_r = 1000; else if (pwm_r < -1000) pwm_r = -1000;

    // 左轮
    if (pwm_l >= 0) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, pwm_l);
    } else {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, 1000 + pwm_l);
    }

    // 右轮
    if (pwm_r >= 0) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_2, pwm_r);
    } else {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_2, 1000 + pwm_r);
    }
}

void Set_Servo(TIM_HandleTypeDef *htim, uint32_t Channel, int angle) {
    if(angle < 0) angle = 0; if(angle > 180) angle = 180;
    int pulse = 500 + (angle * 2000 / 180);
    __HAL_TIM_SET_COMPARE(htim, Channel, pulse);
}

float PID_Compute(PID_Config *pid, float target, float measured, float dt) {
    float error = target - measured;
    pid->integral += error * dt;
    if (pid->integral > 200) pid->integral = 200;     
    if (pid->integral < -200) pid->integral = -200;
    float derivative = (error - pid->prev_error) / dt;
    pid->prev_error = error;
    float output = (pid->Kp * error) + (pid->Ki * pid->integral) + (pid->Kd * derivative);
    if (output > pid->out_limit) output = pid->out_limit; 
    if (output < -pid->out_limit) output = -pid->out_limit;
    return output;
}
/* USER CODE END PFP */

void MX_FREERTOS_Init(void) {
  RobotTaskHandle = osThreadNew(StartRobotTask, NULL, &RobotTask_attributes);
}

/* USER CODE BEGIN Header_StartRobotTask */
/* USER CODE END Header_StartRobotTask */
void StartRobotTask(void *argument)
{
  /* USER CODE BEGIN StartRobotTask */
  char msg[64];

  // 1. 硬件初始化
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1); 
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2); 
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3); 
  
  HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1); 
  HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_2); 
  __HAL_TIM_MOE_ENABLE(&htim8);
  
  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
  
  Set_Servo(&htim4, TIM_CHANNEL_3, CLAW_OPEN);
  Set_Servo(&htim4, TIM_CHANNEL_1, BIG_HOME);
  Set_Servo(&htim4, TIM_CHANNEL_2, SMALL_HOME);

  // 陀螺仪校准 (必须静止)
  MPU6050_Init(); 
  osDelay(200); 
  
  float sum = 0;
  gyro_z_offset = 0.0f;
  for(int i=0; i<200; i++) { 
      sum += MPU6050_Read_GyroZ(); 
      osDelay(5); 
  }
  gyro_z_offset = sum / 200.0f;

  sprintf(msg, "Small 8 Ready. PWM=400. Offset=%.3f\r\n", gyro_z_offset);
  HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);

  int state = 0; 
  float target_omega = 0.0f;
  float total_angle = 0.0f;
  uint32_t last_tick = HAL_GetTick();

  for(;;)
  {
      uint32_t now = HAL_GetTick();
      float dt = (now - last_tick) / 1000.0f;
      if (dt < 0.01f) { osDelay(1); continue; }
      last_tick = now;

      float gyro_z = MPU6050_Read_GyroZ();
      total_angle += gyro_z * dt; 

      switch(state) {
          case 0: // Stop
              if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15) == GPIO_PIN_RESET) {
                  osDelay(200);
                  if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15) == GPIO_PIN_RESET) {
                      state = 1; 
                      total_angle = 0;
                      sprintf(msg, "GO: Small Left\r\n");
                      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 10);
                  }
              }
              break;
              
          case 1: // Left Circle
              target_omega = TARGET_OMEGA; 
              if (total_angle >= 6.25f) { // 360 deg
                  state = 2;
                  total_angle = 0;
                  sprintf(msg, "Switch: Small Right\r\n");
                  HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 10);
              }
              break;
              
          case 2: // Right Circle
              target_omega = -TARGET_OMEGA; 
              if (total_angle <= -6.25f) { // -360 deg
                  state = 0;
                  target_omega = 0;
                  sprintf(msg, "Done!\r\n");
                  HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 10);
              }
              break;
      }

      if (state != 0) {
          float turn_val = PID_Compute(&pid_gyro, target_omega, gyro_z, dt);
          int pwm_l = (int)(BASE_PWM - turn_val);
          int pwm_r = (int)(BASE_PWM + turn_val);
          Set_Motor_PWM(pwm_l, pwm_r);
      } else {
          Set_Motor_PWM(0, 0);
      }
      
      osDelay(20);
  }
  /* USER CODE END StartRobotTask */
}