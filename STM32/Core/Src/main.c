/* USER CODE BEGIN Header */
/**
  ******************************************************************************
- @file           : main.c
- @brief          : Main program body
  ******************************************************************************
- @attention
  *
- Copyright (c) 2026 STMicroelectronics.
- All rights reserved.
  *
- This software is licensed under terms that can be found in the LICENSE file
- in the root directory of this software component.
- If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* Hệ số quy đổi (delta_enc4 * time_factor) -> RPM cho bánh 4.
- Điều chỉnh ENC4_RPM_PER_TICK sao cho RPM bánh 4 khớp tốc độ thực tế khi chạy đều,
- và chỉnh ENC4_SIGN (1.0f hoặc -1.0f) nếu chiều dấu khi tiến/lùi bị ngược. */
#define ENC4_RPM_PER_TICK 14.0f
#define ENC4_SIGN         1.0f
#define MOTOR4_SPEED_TRIM 1.0f
/* Thông số cơ khí thực tế của xe Mecanum (đơn vị: mét) */
/* Đường kính 80mm -> r = 0.04m; trước-sau 23.5cm -> lx = 0.1175m; trái-phải 30cm -> ly = 0.15m */
#define WHEEL_RADIUS   0.04f
#define LX_PLUS_LY     0.2675f
#define RPM_TO_RADPS   0.104719755f
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c2;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
int16_t motor1_encoder_count = 0;
int16_t motor2_encoder_count = 0;
int16_t motor3_encoder_count = 0;
int16_t last_enc1 = 0;
int16_t last_enc2 = 0;
int16_t last_enc3 = 0;
int32_t last_enc4 = 0;

volatile int32_t motor4_encoder_count = 0;

// Cấu trúc PID
typedef struct {
    float kp, ki, kd;

    float error;
    float last_error;
    float integral;
    float output;

    // Giới hạn đầu ra PWM
    float max_output;
    float min_output;

    // Giới hạn riêng cho thành phần tích phân
    float integral_max;
    float integral_min;
} PID_Controller;

PID_Controller pid1, pid2, pid3, pid4;

// Biến tốc độ thực tế (RPM) và tốc độ đặt (Target)
float current_rpm1 = 0, target_rpm1 = 0;
float current_rpm2 = 0, target_rpm2 = 0;
float current_rpm3 = 0, target_rpm3 = 0;
float current_rpm4 = 0, target_rpm4 = 0;

// Vận tốc thân xe tính từ động học thuận (m/s, rad/s)
float robot_vx = 0.0f;
float robot_vy = 0.0f;
float robot_wz = 0.0f;

static float prev_target1 = 50.0f;
static float prev_target2 = 50.0f;
static float prev_target3 = 50.0f;
static float prev_target4 = 50.0f;

// Biến lưu khoảng cách 4 cảm biến (cm)
float dist_top = 0;
float dist_right = 0;
float dist_left = 0;
float dist_bottom = 0;

uint32_t sonar_tick = 0;
uint8_t sonar_index = 0;

#define RX_BUFFER_SIZE 32
uint8_t rx_data;
uint8_t rx_buffer[RX_BUFFER_SIZE];
uint8_t rx_index = 0;
volatile uint8_t data_received_flag = 0;

#define MPU6050_ADDR (0x68 << 1)
#define MPU6050_REG_PWR_MGMT_1 0x6B
#define MPU6050_REG_WHO_AM_I   0x75
#define MPU6050_REG_ACCEL_XOUT_H 0x3B

uint8_t imu_who_am_i = 0;
int16_t accel_x_raw, accel_y_raw, accel_z_raw;
int16_t gyro_x_raw, gyro_y_raw, gyro_z_raw;
float imu_ax = 0.0f, imu_ay = 0.0f, imu_az = 9.80665f;
float imu_gx = 0.0f, imu_gy = 0.0f, imu_gz = 0.0f;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_I2C2_Init(void);
/* USER CODE BEGIN PFP */
float compute_pid(PID_Controller *pid, float setpoint,
                  float measured, float dt_scale);
static void Set_Motor_Signed_PWM(GPIO_TypeDef *in1_port, uint16_t in1_pin,
                                 GPIO_TypeDef *in2_port, uint16_t in2_pin,
                                 TIM_HandleTypeDef *htim, uint32_t channel,
                                 float cmd, uint8_t invert_dir);
static void Update_Target_With_Dir_Reset(float new_target, float *target_var,
                                         float *prev_target, PID_Controller *pid);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void DWT_Init(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void delay_us(uint32_t us) {
    uint32_t startTicks = DWT->CYCCNT;
    uint32_t delayTicks = us * (SystemCoreClock / 1000000);
    while ((DWT->CYCCNT - startTicks) < delayTicks);
}

float HC_SR04_Read(GPIO_TypeDef* Trig_Port, uint16_t Trig_Pin, GPIO_TypeDef* Echo_Port, uint16_t Echo_Pin) {
    HAL_GPIO_WritePin(Trig_Port, Trig_Pin, GPIO_PIN_SET);
    delay_us(10);
    HAL_GPIO_WritePin(Trig_Port, Trig_Pin, GPIO_PIN_RESET);

    uint32_t timeout = 30000;
    while (HAL_GPIO_ReadPin(Echo_Port, Echo_Pin) == GPIO_PIN_RESET) {
        timeout--;
        if (timeout == 0) return -1.0f;
    }

    uint32_t start_time = DWT->CYCCNT;
    while (HAL_GPIO_ReadPin(Echo_Port, Echo_Pin) == GPIO_PIN_SET) {
        if ((DWT->CYCCNT - start_time) / (SystemCoreClock / 1000000) > 25000) {
            break;
        }
    }
    uint32_t elapsed_time = (DWT->CYCCNT - start_time) / (SystemCoreClock / 1000000);

    return (float)elapsed_time / 58.0f;
}

static void Set_Motor_Signed_PWM(GPIO_TypeDef *in1_port, uint16_t in1_pin,
                                 GPIO_TypeDef *in2_port, uint16_t in2_pin,
                                 TIM_HandleTypeDef *htim, uint32_t channel,
                                 float cmd, uint8_t invert_dir)
{
    float mag = (cmd < 0.0f) ? -cmd : cmd;
    if (mag > 999.0f) mag = 999.0f;

    uint8_t forward = (cmd >= 0.0f) ? 1U : 0U;
    if (invert_dir) forward = (forward) ? 0U : 1U;

    if (mag < 2.0f)
    {
        HAL_GPIO_WritePin(in1_port, in1_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(in2_port, in2_pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(htim, channel, 0U);
    }
    else if (forward)
    {
        HAL_GPIO_WritePin(in1_port, in1_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(in2_port, in2_pin, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(htim, channel, (uint32_t)mag);
    }
    else
    {
        HAL_GPIO_WritePin(in1_port, in1_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(in2_port, in2_pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(htim, channel, (uint32_t)mag);
    }
}

static void Update_Target_With_Dir_Reset(float new_target, float *target_var,
                                         float *prev_target, PID_Controller *pid)
{
    if ((*prev_target > 0.0f && new_target < 0.0f) ||
        (*prev_target < 0.0f && new_target > 0.0f) ||
        (new_target == 0.0f && *prev_target != 0.0f))
    {
        pid->integral = (new_target < 0.0f) ? -120.0f : 0.0f;
        pid->last_error = 0.0f;
        pid->output = 0.0f;
    }
    *target_var = new_target;
    *prev_target = new_target;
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
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_USART2_UART_Init();
  MX_I2C2_Init();
  /* USER CODE BEGIN 2 */
  HAL_UART_Receive_IT(&huart2, &rx_data, 1);

  DWT_Init();
  __HAL_TIM_MOE_ENABLE(&htim1);

  // --- ĐỘNG CƠ 1 ---
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
  HAL_GPIO_WritePin(GPIOB, MOTOR1_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, MOTOR1_IN2_Pin, GPIO_PIN_SET);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 10);

  // --- ĐỘNG CƠ 2 (BIN1 -> PB3, BIN2 -> PC14) ---
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
  HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
  HAL_GPIO_WritePin(GPIOB, MOTOR2_IN1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOC, MOTOR2_IN2_Pin, GPIO_PIN_RESET);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 10);

  // --- ĐỘNG CƠ 3 ---
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
  HAL_GPIO_WritePin(GPIOB, MOTOR3_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, MOTOR3_IN2_Pin, GPIO_PIN_SET);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 10);

  // --- ĐỘNG CƠ 4 ---
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_GPIO_WritePin(GPIOB, MOTOR4_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, MOTOR4_IN2_Pin, GPIO_PIN_SET);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 10);

  // Khởi tạo PID 2 chiều cho 4 động cơ
  pid1.integral_min = -1500.0f;
  pid1.integral_max =  1500.0f;

  pid2.integral_min = -1500.0f;
  pid2.integral_max =  1500.0f;

  pid3.integral_min = -1500.0f;
  pid3.integral_max =  1500.0f;

  pid4.integral_min = -1200.0f;
  pid4.integral_max =  1200.0f;

  pid1.kp = 1.8f;
  pid1.ki = 0.07f;
  pid1.kd = 0.0f;
  pid1.max_output = 999.0f;
  pid1.min_output = -999.0f;

  pid2.kp = 1.9f;
  pid2.ki = 0.095f;
  pid2.kd = 0.0f;
  pid2.max_output = 999.0f;
  pid2.min_output = -999.0f;

  pid3.kp = 1.8f;
  pid3.ki = 0.0875f;
  pid3.kd = 0.0f;
  pid3.max_output = 999.0f;
  pid3.min_output = -999.0f;

  pid4.kp = 1.9f;
  pid4.ki = 0.1f;
  pid4.kd = 0.0f;
  pid4.max_output = 999.0f;
  pid4.min_output = -999.0f;

  uint8_t check = 0;
  uint8_t wake_cmd = 0x00;

  HAL_I2C_Mem_Read(&hi2c2, MPU6050_ADDR, MPU6050_REG_WHO_AM_I, 1, &check, 1, 100);
  imu_who_am_i = check;
  HAL_I2C_Mem_Write(&hi2c2, MPU6050_ADDR, MPU6050_REG_PWR_MGMT_1, 1, &wake_cmd, 1, 100);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  uint32_t last_tick = 0;
  uint32_t telemetry_tick = 0;
  uint32_t imu_tick = 0;

  while (1)
  {
    uint32_t now = HAL_GetTick();

    if (data_received_flag)
    {
      data_received_flag = 0;

      float t1, t2, t3, t4;
      if (sscanf((char *)rx_buffer, "%f,%f,%f,%f", &t1, &t2, &t3, &t4) == 4)
      {
        float trimmed_t4 = t4 * MOTOR4_SPEED_TRIM;
        Update_Target_With_Dir_Reset(t1, &target_rpm1, &prev_target1, &pid1);
        Update_Target_With_Dir_Reset(t2, &target_rpm2, &prev_target2, &pid2);
        Update_Target_With_Dir_Reset(t3, &target_rpm3, &prev_target3, &pid3);
        Update_Target_With_Dir_Reset(trimmed_t4, &target_rpm4, &prev_target4, &pid4);
      }
    }

    // 1. Nhịp lấy mẫu và tính toán PID không chặn mỗi 10ms
    if (now - last_tick >= 10)
    {
      uint32_t dt_ms = now - last_tick;
      last_tick = now;

      float dt_scale = (float)dt_ms / 10.0f;
      float time_factor = 10.0f / (float)dt_ms;

      int16_t raw_enc1 = (int16_t)__HAL_TIM_GET_COUNTER(&htim2);
      int16_t raw_enc2 = (int16_t)__HAL_TIM_GET_COUNTER(&htim3);
      int16_t raw_enc3 = (int16_t)__HAL_TIM_GET_COUNTER(&htim4);

      __disable_irq();
      int32_t raw_enc4 = motor4_encoder_count;
      __enable_irq();

      int16_t delta_enc1 = (int16_t)(raw_enc1 - last_enc1);
      int16_t delta_enc2 = (int16_t)(raw_enc2 - last_enc2);
      int16_t delta_enc3 = (int16_t)(raw_enc3 - last_enc3);
      int32_t delta_enc4 = raw_enc4 - last_enc4;

      last_enc1 = raw_enc1;
      last_enc2 = raw_enc2;
      last_enc3 = raw_enc3;
      last_enc4 = raw_enc4;

      current_rpm1 = (float)delta_enc1 * 4.545f * time_factor;
      current_rpm2 = -(float)delta_enc2 * 4.545f * time_factor;
      current_rpm3 = (float)delta_enc3 * 4.545f * time_factor;
      current_rpm4 = ENC4_SIGN * (float)delta_enc4 * ENC4_RPM_PER_TICK * time_factor;

      // Động học thuận Mecanum (1=FL, 2=FR, 3=RL, 4=RR): đổi RPM -> rad/s rồi tính (vx, vy, wz)
      float w1 = current_rpm1 * RPM_TO_RADPS;
      float w2 = current_rpm2 * RPM_TO_RADPS;
      float w3 = current_rpm3 * RPM_TO_RADPS;
      float w4 = current_rpm4 * RPM_TO_RADPS;

      robot_vx = (WHEEL_RADIUS / 4.0f) * (w1 + w2 + w3 + w4);
      robot_vy = (WHEEL_RADIUS / 4.0f) * (-w1 + w2 + w3 - w4);
      robot_wz = (WHEEL_RADIUS / (4.0f * LX_PLUS_LY)) * (-w1 + w2 - w3 + w4);

      float pwm1 = compute_pid(&pid1, target_rpm1, current_rpm1, dt_scale);
      float pwm2 = compute_pid(&pid2, target_rpm2, current_rpm2, dt_scale);
      float pwm3 = compute_pid(&pid3, target_rpm3, current_rpm3, dt_scale);
      float pwm4 = compute_pid(&pid4, target_rpm4, current_rpm4, dt_scale);

      Set_Motor_Signed_PWM(GPIOB, MOTOR1_IN1_Pin, GPIOB, MOTOR1_IN2_Pin, &htim1, TIM_CHANNEL_3, pwm1, 0);
      Set_Motor_Signed_PWM(GPIOB, MOTOR2_IN1_Pin, GPIOC, MOTOR2_IN2_Pin, &htim1, TIM_CHANNEL_4, pwm2, 1);
      Set_Motor_Signed_PWM(GPIOB, MOTOR3_IN1_Pin, GPIOB, MOTOR3_IN2_Pin, &htim1, TIM_CHANNEL_1, pwm3, 0);
      Set_Motor_Signed_PWM(GPIOB, MOTOR4_IN1_Pin, GPIOB, MOTOR4_IN2_Pin, &htim1, TIM_CHANNEL_2, pwm4, 0);
    }

    // 2. Quét cảm biến siêu âm (mỗi 25ms đo luân phiên 1 cảm biến)
    if (now - sonar_tick >= 25)
    {
      sonar_tick = now;

      switch (sonar_index)
      {
        case 0:
          dist_top = HC_SR04_Read(GPIOA, GPIO_PIN_4, GPIOA, GPIO_PIN_5);
          break;
        case 1:
          dist_right = HC_SR04_Read(GPIOA, GPIO_PIN_12, GPIOA, GPIO_PIN_15);
          break;
        case 2:
          dist_left = HC_SR04_Read(GPIOB, GPIO_PIN_13, GPIOB, GPIO_PIN_14);
          break;
        case 3:
          dist_bottom = HC_SR04_Read(GPIOC, GPIO_PIN_13, GPIOC, GPIO_PIN_15);
          break;
      }

      sonar_index = (sonar_index + 1) % 4;
    }

    // 3. Đọc MPU-6050 qua I2C2 mỗi 10ms (~100Hz)
    if (now - imu_tick >= 10)
    {
      imu_tick = now;
      uint8_t raw_data[14];

      if (HAL_I2C_Mem_Read(&hi2c2, MPU6050_ADDR, MPU6050_REG_ACCEL_XOUT_H, 1, raw_data, 14, 20) == HAL_OK)
      {
        accel_x_raw = (int16_t)((raw_data[0] << 8) | raw_data[1]);
        accel_y_raw = (int16_t)((raw_data[2] << 8) | raw_data[3]);
        accel_z_raw = (int16_t)((raw_data[4] << 8) | raw_data[5]);
        gyro_x_raw  = (int16_t)((raw_data[8] << 8) | raw_data[9]);
        gyro_y_raw  = (int16_t)((raw_data[10] << 8) | raw_data[11]);
        gyro_z_raw  = (int16_t)((raw_data[12] << 8) | raw_data[13]);

        const float ACCEL_SCALE = 9.80665f / 16384.0f;
        const float GYRO_SCALE  = (3.14159265f / 180.0f) / 131.0f;

        imu_ax = (float)accel_x_raw * ACCEL_SCALE;
        imu_ay = (float)accel_y_raw * ACCEL_SCALE;
        imu_az = (float)accel_z_raw * ACCEL_SCALE;
        imu_gx = (float)gyro_x_raw  * GYRO_SCALE;
        imu_gy = (float)gyro_y_raw  * GYRO_SCALE;
        imu_gz = (float)gyro_z_raw  * GYRO_SCALE;
      }
    }

    // 4. Phản hồi telemetry về Pi 5 qua USART2 mỗi 50ms
    if (now - telemetry_tick >= 50)
    {
      telemetry_tick = now;

      char tx_buf[192];
      unsigned int d_top    = (dist_top > 0.0f)    ? (unsigned int)dist_top    : 0U;
      unsigned int d_right  = (dist_right > 0.0f)  ? (unsigned int)dist_right  : 0U;
      unsigned int d_bottom = (dist_bottom > 0.0f) ? (unsigned int)dist_bottom : 0U;
      unsigned int d_left   = (dist_left > 0.0f)   ? (unsigned int)dist_left   : 0U;

      int len = snprintf(tx_buf, sizeof(tx_buf),
                         "%.1f,%.1f,%.1f,%.1f|%u,%u,%u,%u|%.3f,%.3f,%.3f,%.3f,%.3f,%.3f|%.3f,%.3f,%.3f\n",
                         current_rpm1, current_rpm2, current_rpm3, current_rpm4,
                         d_top, d_right, d_bottom, d_left,
                         imu_ax, imu_ay, imu_az, imu_gx, imu_gy, imu_gz,
                         robot_vx, robot_vy, robot_wz);

      if (len > 0 && len < (int)sizeof(tx_buf))
      {
        HAL_UART_Transmit(&huart2, (uint8_t*)tx_buf, (uint16_t)len, 50);
      }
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

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 100000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 71;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 999;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 65535;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim4, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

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
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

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
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, TRIG_BOTTOM_Pin|MOTOR2_IN2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, TRIG_TOP_Pin|TRIG_RIGHT_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, MOTOR1_IN1_Pin|MOTOR1_IN2_Pin|MOTOR3_IN1_Pin|TRIG_LEFT_Pin
                          |MOTOR3_IN2_Pin|MOTOR2_IN1_Pin|MOTOR4_IN1_Pin|MOTOR4_IN2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : TRIG_BOTTOM_Pin MOTOR2_IN2_Pin */
  GPIO_InitStruct.Pin = TRIG_BOTTOM_Pin|MOTOR2_IN2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : ECHO_BOTTOM_Pin */
  GPIO_InitStruct.Pin = ECHO_BOTTOM_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(ECHO_BOTTOM_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : TRIG_TOP_Pin TRIG_RIGHT_Pin */
  GPIO_InitStruct.Pin = TRIG_TOP_Pin|TRIG_RIGHT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : ECHO_TOP_Pin ECHO_RIGHT_Pin */
  GPIO_InitStruct.Pin = ECHO_TOP_Pin|ECHO_RIGHT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : MOTOR1_IN1_Pin MOTOR1_IN2_Pin MOTOR3_IN1_Pin TRIG_LEFT_Pin
                           MOTOR3_IN2_Pin MOTOR2_IN1_Pin MOTOR4_IN1_Pin MOTOR4_IN2_Pin */
  GPIO_InitStruct.Pin = MOTOR1_IN1_Pin|MOTOR1_IN2_Pin|MOTOR3_IN1_Pin|TRIG_LEFT_Pin
                          |MOTOR3_IN2_Pin|MOTOR2_IN1_Pin|MOTOR4_IN1_Pin|MOTOR4_IN2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : ECHO_LEFT_Pin */
  GPIO_InitStruct.Pin = ECHO_LEFT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(ECHO_LEFT_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : ENC4_CHA_Pin */
  GPIO_InitStruct.Pin = ENC4_CHA_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(ENC4_CHA_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : ENC4_CHB_Pin */
  GPIO_InitStruct.Pin = ENC4_CHB_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(ENC4_CHB_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI4_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI4_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
static uint32_t last_interrupt_time = 0;

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == ENC4_CHA_Pin)
    {
        uint32_t current_time = DWT->CYCCNT;

        if ((current_time - last_interrupt_time) > (SystemCoreClock / 1000000) * 10)
        {
            last_interrupt_time = current_time;

            if (HAL_GPIO_ReadPin(GPIOB, ENC4_CHB_Pin) == GPIO_PIN_RESET)
            {
                motor4_encoder_count--;
            }
            else
            {
                motor4_encoder_count++;
            }
        }
    }
}

float compute_pid(PID_Controller *pid, float setpoint,
                  float measured, float dt_scale)
{
    if (setpoint == 0.0f)
    {
        pid->error = 0.0f - measured;
        pid->integral = 0.0f;
        pid->last_error = 0.0f;
        pid->output = 0.0f;
        return 0.0f;
    }

    pid->error = setpoint - measured;

    float p_term = pid->kp * pid->error;

    float integral_candidate =
        pid->integral + pid->error * dt_scale;

    if (integral_candidate > pid->integral_max)
        integral_candidate = pid->integral_max;

    if (integral_candidate < pid->integral_min)
        integral_candidate = pid->integral_min;

    float derivative =
        (pid->error - pid->last_error) / dt_scale;

    float d_term = pid->kd * derivative;

    float output_candidate =
        p_term + pid->ki * integral_candidate + d_term;

    if (!((output_candidate > pid->max_output &&
           pid->error > 0.0f) ||
          (output_candidate < pid->min_output &&
           pid->error < 0.0f)))
    {
        pid->integral = integral_candidate;
    }

    pid->output =
        p_term + pid->ki * pid->integral + d_term;

    if (pid->output > pid->max_output)
        pid->output = pid->max_output;

    if (pid->output < pid->min_output)
        pid->output = pid->min_output;

    pid->last_error = pid->error;

    return pid->output;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        if (rx_data == '\n' || rx_data == '\r')
        {
            rx_buffer[rx_index] = '\0';
            data_received_flag = 1;
            rx_index = 0;
        }
        else
        {
            if (rx_index < (RX_BUFFER_SIZE - 1))
            {
                rx_buffer[rx_index++] = rx_data;
            }
            else
            {
                rx_index = 0;
            }
        }

        HAL_UART_Receive_IT(&huart2, &rx_data, 1);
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
  /*User can add his own implementation to report the HAL error return state */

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
