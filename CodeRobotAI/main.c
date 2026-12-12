/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define CONTROL_PERIOD_MS        100U

/* Muc tieu toc do */
#define TARGET_COUNT_100MS 120.0f

/* PWM */
#define PWM_MAX                  4199
#define PWM_SAFE_MAX             4199
#define PWM_BASE                 1500
#define PWM_START                1500

/* PWM feed-forward da calibration tu dong */
#define PWM_FF_FL                1500
#define PWM_FF_FR                1800
#define PWM_FF_RL                1500
#define PWM_FF_RR                1500
#define PID_OUTPUT_MAX           700.0f

/* Cân bằng 4 bánh: mặc định không tạo lệch trái/phải; PID encoder + MPU6050 giữ hướng. */
#define STRAIGHT_LEFT_TRIM       1.00f
#define STRAIGHT_RIGHT_TRIM      1.00f

/* Hiệu chỉnh riêng từng bánh. Khởi tạo 1.00 để 4 bánh cùng mục tiêu.
 * Sau khi đo encoder thực tế có thể tinh chỉnh từng bánh độc lập. */
#define CAL_FL 1.00f
#define CAL_FR 1.00f
#define CAL_RL 1.00f
#define CAL_RR 1.00f

/* PID */
#define PID_KP                   3.0f
#define PID_KI                   0.40f
#define PID_KD                   0.0f
#define PID_INTEGRAL_MAX         2000.0f

/* HC-SR04 */
/* MPU6050 */
/* ESP32 */
#define ESP32_TELEMETRY_PERIOD_MS 0U

#define ESP32_RX_BUFFER_SIZE 64
#define OBSTACLE_DISTANCE_CM          25.0f
#define OBSTACLE_STOP_TIME_MS         0U

#define ENCODER_COUNTS_PER_WHEEL_REV  1562.0f
#define WHEEL_DIAMETER_MM             65.0f

#define REVERSE_STEP_CM               10.0f

#define REVERSE_STEP_COUNTS ((REVERSE_STEP_CM * ENCODER_COUNTS_PER_WHEEL_REV) / (3.1415926f * WHEEL_DIAMETER_MM))
#define OBSTACLE_TURN_TIME_MS         300U
#define CENTERING_TURN_TIME_MS         100U
#define SIDE_BALANCE_TOLERANCE_CM      2.0f

#define AVOID_TURN_TIME_MS             1300U
#define AVOID_PASS_TIME_MS             3000U
#define AVOID_RECHECK_WAIT_MS          3000U
#define AVOID_SEARCH_TURN_TIME_MS      1500U
#define AVOID_TURN_TARGET              100.0f
#define AVOID_TURN_FF                  0.65f

#define AUTONOMOUS_TEST 0
/* ========================= AUTO 4-WHEEL CALIBRATION ========================= */
#define CAL_PWM_START            1500
#define CAL_PWM_END              2000
#define CAL_PWM_STEP             100
#define CAL_SETTLE_MS            1000U
#define CAL_MEASURE_MS           500U
#define CAL_TARGET_SPEED         TARGET_COUNT_100MS
#define CAL_LEVELS               (((CAL_PWM_END - CAL_PWM_START) / CAL_PWM_STEP) + 1)


/* ========================= MPU6050 ========================= */
#define MPU6050_ADDR                 (0x68U << 1)
#define MPU6050_REG_WHO_AM_I         0x75U
#define MPU6050_REG_PWR_MGMT_1       0x6BU
#define MPU6050_REG_SMPLRT_DIV       0x19U
#define MPU6050_REG_CONFIG            0x1AU
#define MPU6050_REG_GYRO_CONFIG       0x1BU
#define MPU6050_REG_ACCEL_CONFIG      0x1CU
#define MPU6050_REG_GYRO_ZOUT_H       0x47U
#define MPU6050_GYRO_SENSITIVITY      131.0f
#define MPU6050_CALIBRATION_SAMPLES   300U
#define HEADING_KP                    3.0f
#define HEADING_MAX_CORRECTION        50.0f
#define HEADING_DEADBAND_DEG          1.0f
#define HEADING_LEFT_RIGHT_SIGN       1.0f

/* ========================= DELIVERY ========================= */
#define DELIVERY_STOP_DISTANCE_CM     15.0f
#define DELIVERY_WAIT_MS              10000U
#define TARGET_LOST_TIMEOUT_MS        2500U
#define SEARCH_STEP_DEG               20.0f
#define SEARCH_STEP_TIME_MS            300U
#define SEARCH_CAPTURE_WAIT_MS        500U
#define SEARCH_MAX_STEPS               18U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim5;
TIM_HandleTypeDef htim6;
TIM_HandleTypeDef htim8;
TIM_HandleTypeDef htim12;

UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */

/* ========================= UART3 <-> ESP32 ========================= */
uint8_t esp32_rx_byte;
char esp32_rx_buffer[ESP32_RX_BUFFER_SIZE];
char esp32_command_pending[ESP32_RX_BUFFER_SIZE];
volatile uint8_t esp32_rx_index = 0;
volatile uint8_t esp32_command_ready = 0;
volatile uint8_t esp32_command_received = 0U;
uint32_t esp32_last_sequence = 0U;

/* ========================= ROBOT COMMAND ========================= */
typedef enum
{
    ROBOT_STOP = 0,
    ROBOT_FORWARD,
    ROBOT_BACKWARD,
    ROBOT_LEFT,
    ROBOT_RIGHT
} Robot_Command_t;

volatile Robot_Command_t robot_command = ROBOT_STOP;
Robot_Command_t effective_command = ROBOT_STOP;

/* ========================= PID ========================= */
typedef struct
{
    float Kp;
    float Ki;
    float Kd;
    float integral;
    float previous_error;
} PID_Controller;

PID_Controller pid_FL = {PID_KP, PID_KI, PID_KD, 0.0f, 0.0f};
PID_Controller pid_FR = {PID_KP, PID_KI, PID_KD, 0.0f, 0.0f};
PID_Controller pid_RL = {PID_KP, PID_KI, PID_KD, 0.0f, 0.0f};
PID_Controller pid_RR = {PID_KP, PID_KI, PID_KD, 0.0f, 0.0f};

/* Tốc độ thực tế 4 bánh được điều khiển độc lập bằng encoder PID.
 * CAL_FL/FR/RL/RR mặc định = 1.00, không thiên bên nào. */

/* ========================= ENCODER ========================= */
int32_t encoder_FL_previous = 0;
int32_t encoder_FR_previous = 0;
int32_t encoder_RL_previous = 0;
int32_t encoder_RR_previous = 0;

int32_t encoder_FL_delta = 0;
int32_t encoder_FR_delta = 0;
int32_t encoder_RL_delta = 0;
int32_t encoder_RR_delta = 0;

volatile int32_t speed_FL = 0;
volatile int32_t speed_FR = 0;
volatile int32_t speed_RL = 0;
volatile int32_t speed_RR = 0;

/* ========================= PWM / TARGET ========================= */
volatile int16_t pwm_debug_FL = 0;
volatile int16_t pwm_debug_FR = 0;
volatile int16_t pwm_debug_RL = 0;
volatile int16_t pwm_debug_RR = 0;

float target_FL = 0.0f;
float target_FR = 0.0f;
float target_RL = 0.0f;
float target_RR = 0.0f;

/* Feed-forward scale dùng riêng cho pha xoay tránh vật cản.
 * Bình thường = 1.0; gần góc đích sẽ giảm để chống vượt góc. */
float motion_ff_scale = 1.0f;

volatile uint8_t cal_running = 0U;
volatile uint8_t cal_finished = 0U;
volatile uint8_t cal_level = 0U;
volatile uint16_t cal_pwm_now = 0U;
volatile uint32_t cal_level_start_ms = 0U;
volatile uint32_t cal_sum_count = 0U;
volatile float cal_sum_FL = 0.0f, cal_sum_FR = 0.0f;
volatile float cal_sum_RL = 0.0f, cal_sum_RR = 0.0f;
volatile float cal_speed_avg_FL[CAL_LEVELS];
volatile float cal_speed_avg_FR[CAL_LEVELS];
volatile float cal_speed_avg_RL[CAL_LEVELS];
volatile float cal_speed_avg_RR[CAL_LEVELS];
volatile uint16_t cal_pwm_log[CAL_LEVELS];
volatile uint16_t cal_best_pwm_FL = 0U, cal_best_pwm_FR = 0U;
volatile uint16_t cal_best_pwm_RL = 0U, cal_best_pwm_RR = 0U;
volatile float cal_best_error_FL = 99999.0f, cal_best_error_FR = 99999.0f;
volatile float cal_best_error_RL = 99999.0f, cal_best_error_RR = 99999.0f;


/* ========================= TIMING ========================= */
uint32_t last_control_time = 0;
uint32_t last_esp32_telemetry_time = 0;

/* ========================= HC-SR04 ========================= */
float distance_front = 0.0f;
float distance_left = 0.0f;
float distance_right = 0.0f;

/* ========================= OBSTACLE STATE ========================= */
typedef enum
{
    OBSTACLE_NORMAL = 0,
    OBSTACLE_TURNING,
    OBSTACLE_WAITING,
    OBSTACLE_REVERSING,
    OBSTACLE_REVERSE_CHECK
} Obstacle_State_t;

Obstacle_State_t obstacle_state = OBSTACLE_NORMAL;
uint32_t obstacle_turn_start_time = 0;
uint32_t obstacle_wait_start_time = 0;
float reverse_step_accumulated = 0.0f;
int8_t obstacle_turn_direction = 0;

/* ========================= MPU6050 / HEADING ========================= */
uint8_t mpu6050_ready = 0U;
float gyro_z_bias_dps = 0.0f;
float yaw_deg = 0.0f;
float heading_target_deg = 0.0f;
uint32_t last_imu_time = 0U;
uint32_t last_target_time = 0U;
Robot_Command_t previous_motion_command = ROBOT_STOP;
uint8_t heading_hold_enabled = 0U;

/* ========================= DELIVERY STATE ========================= */
typedef enum
{
    TARGET_NONE = 0,
    TARGET_A,
    TARGET_B
} Target_t;

typedef enum
{
    DELIVERY_GO_TO_B = 0,
    DELIVERY_APPROACH_B,
    DELIVERY_WAIT_B,
    DELIVERY_RETURN_TURN,
    DELIVERY_GO_TO_A,
    DELIVERY_APPROACH_A,
    DELIVERY_SEARCH_TARGET,
    DELIVERY_SEARCH_ROTATE,
    DELIVERY_SEARCH_CONFIRM,
    DELIVERY_SEARCH_FAILED,
    DELIVERY_DONE
} Delivery_State_t;

volatile Target_t ai_target = TARGET_NONE;
Delivery_State_t delivery_state = DELIVERY_GO_TO_B;
Target_t delivery_target = TARGET_B;
uint32_t delivery_wait_start = 0U;
uint32_t delivery_return_turn_start = 0U;
#define DELIVERY_RETURN_TURN_TIME_MS 8400U
uint32_t target_lost_start = 0U;
uint32_t search_rotate_start = 0U;
uint32_t search_confirm_start = 0U;
uint16_t search_step_count = 0U;
float search_start_yaw = 0.0f;
int8_t search_direction = 1;
Robot_Command_t delivery_command = ROBOT_STOP;
uint8_t target_seen_once = 0U;
volatile uint8_t target_visible_now = 0U;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM5_Init(void);
static void MX_TIM6_Init(void);
static void MX_TIM8_Init(void);
static void MX_TIM12_Init(void);
static void MX_USART3_UART_Init(void);
/* USER CODE BEGIN PFP */
/* Prototypes for functions defined later in this file */
void Motor_FL(int pwm);
void Motor_FR(int pwm);
void Motor_RL(int pwm);
void Motor_RR(int pwm);
void Motor_Stop_All(void);
void Encoder_Update(void);
void Motor_PID_Update(void);
void Robot_Forward(void);
void Robot_Backward(void);
void Robot_Left(void);
void Robot_Right(void);
void Robot_Stop(void);
void Calibration_Set_PWM(uint16_t pwm);
float HCSR04_Read(GPIO_TypeDef *TRIG_PORT,
                  uint16_t TRIG_PIN,
                  GPIO_TypeDef *ECHO_PORT,
                  uint16_t ECHO_PIN);

void HCSR04_Update(void);
void Obstacle_Avoidance_Update(void);
void MPU6050_Init(void);
void MPU6050_Update(void);
void MPU6050_Set_Heading_Hold(Robot_Command_t command);
float Heading_Correction(void);

void ESP32_Send_ACK(uint32_t sequence);
void ESP32_Send_Event(const char *event_name);
void ESP32_Send_Telemetry(void);
void ESP32_Process_Command(char *command);
void Delivery_Update(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_I2C1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM5_Init();
  MX_TIM6_Init();
  MX_TIM8_Init();
  MX_TIM12_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
  HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_4);
  HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_2);

  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim8, TIM_CHANNEL_ALL);

  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_2, GPIO_PIN_SET);

  __HAL_TIM_SET_COUNTER(&htim2, 0);
  __HAL_TIM_SET_COUNTER(&htim3, 0);
  __HAL_TIM_SET_COUNTER(&htim4, 0);
  __HAL_TIM_SET_COUNTER(&htim8, 0);

  encoder_FL_previous = 0;
  encoder_FR_previous = 0;
  encoder_RL_previous = 0;
  encoder_RR_previous = 0;

  Motor_Stop_All();

  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  /* MPU6050: calibrate gyro while robot is stationary, then lock initial heading. */
  MPU6050_Init();
  last_imu_time = HAL_GetTick();

  /* Final integrated mode: wait for AI/ESP32 command at startup. */
  robot_command = ROBOT_STOP;
  effective_command = ROBOT_STOP;
  delivery_command = ROBOT_STOP;
  esp32_command_received = 0U;
  cal_running = 0U;
  cal_finished = 1U;
  motion_ff_scale = 1.0f;
  heading_hold_enabled = 0U;
  Robot_Stop();

  /* Start byte-by-byte UART reception. The callback rearms it after every byte. */
  HAL_UART_Receive_IT(&huart3, &esp32_rx_byte, 1);

  last_control_time = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint32_t now = HAL_GetTick();

    if ((now - last_esp32_telemetry_time) >= 500U)
    {
        last_esp32_telemetry_time = now;
        ESP32_Send_Telemetry();
    }

    if ((now - last_control_time) >= CONTROL_PERIOD_MS)
    {
        last_control_time = now;

        /* 1. Update feedback/sensors. */
        Encoder_Update();
        MPU6050_Update();
        HCSR04_Update();

        /* 2. Process the latest command received from ESP32-CAM/OpenAI. */
        if (esp32_command_ready)
        {
            char command_copy[ESP32_RX_BUFFER_SIZE];

            __disable_irq();
            memcpy(command_copy, esp32_command_pending, ESP32_RX_BUFFER_SIZE);
            esp32_command_ready = 0U;
            __enable_irq();

            ESP32_Process_Command(command_copy);
        }

        /* 3. Delivery FSM converts AI target/command into the base motion. */
        Delivery_Update();
        effective_command = delivery_command;
        robot_command = delivery_command;

        /* 4. HC-SR04 has higher priority and may override the AI command. */
        Obstacle_Avoidance_Update();

        /* 5. Encoder PID generates the final motor PWM. */
        Motor_PID_Update();
    }

  /* USER CODE END 3 */
  }
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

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
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 4199;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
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
  sConfig.IC1Filter = 4;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 4;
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
  sConfig.IC1Filter = 4;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 4;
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
  sConfig.IC1Filter = 4;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 4;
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
  * @brief TIM5 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM5_Init(void)
{

  /* USER CODE BEGIN TIM5_Init 0 */

  /* USER CODE END TIM5_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM5_Init 1 */

  /* USER CODE END TIM5_Init 1 */
  htim5.Instance = TIM5;
  htim5.Init.Prescaler = 0;
  htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim5.Init.Period = 4199;
  htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim5) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim5, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim5) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim5, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim5, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim5, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM5_Init 2 */

  /* USER CODE END TIM5_Init 2 */
  HAL_TIM_MspPostInit(&htim5);

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 83;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 65535;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

}

/**
  * @brief TIM8 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM8_Init(void)
{

  /* USER CODE BEGIN TIM8_Init 0 */

  /* USER CODE END TIM8_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM8_Init 1 */

  /* USER CODE END TIM8_Init 1 */
  htim8.Instance = TIM8;
  htim8.Init.Prescaler = 0;
  htim8.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim8.Init.Period = 65535;
  htim8.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim8.Init.RepetitionCounter = 0;
  htim8.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 4;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 4;
  if (HAL_TIM_Encoder_Init(&htim8, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim8, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM8_Init 2 */

  /* USER CODE END TIM8_Init 2 */

}

/**
  * @brief TIM12 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM12_Init(void)
{

  /* USER CODE BEGIN TIM12_Init 0 */

  /* USER CODE END TIM12_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM12_Init 1 */

  /* USER CODE END TIM12_Init 1 */
  htim12.Instance = TIM12;
  htim12.Init.Prescaler = 0;
  htim12.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim12.Init.Period = 4199;
  htim12.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim12.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim12) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim12, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim12) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim12, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim12, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM12_Init 2 */

  /* USER CODE END TIM12_Init 2 */
  HAL_TIM_MspPostInit(&htim12);

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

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
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(MOTOR_EN_GPIO_Port, MOTOR_EN_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_0|GPIO_PIN_4|GPIO_PIN_6, GPIO_PIN_RESET);

  /*Configure GPIO pin : MOTOR_EN_Pin */
  GPIO_InitStruct.Pin = MOTOR_EN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(MOTOR_EN_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : PD0 PD4 PD6 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_4|GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pins : PD1 PD5 PD7 */
  GPIO_InitStruct.Pin = GPIO_PIN_1|GPIO_PIN_5|GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/* =========================================================
 * MOTOR FL
 * TIM1 CH1 = RPWM
 * TIM1 CH2 = LPWM
 * ========================================================= */

void Motor_FL(int pwm)
{
    if (pwm > PWM_MAX)
        pwm = PWM_MAX;

    if (pwm < -PWM_MAX)
        pwm = -PWM_MAX;

    if (pwm > 0)
    {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pwm);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
    }
    else if (pwm < 0)
    {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, -pwm);
    }
    else
    {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
    }
}


/* =========================================================
 * MOTOR FR
 * TIM1 CH3 = RPWM
 * TIM1 CH4 = LPWM
 * Positive PWM = Forward
 * ========================================================= */
void Motor_FR(int pwm)
{
    if (pwm > PWM_MAX)
        pwm = PWM_MAX;

    if (pwm < -PWM_MAX)
        pwm = -PWM_MAX;

    if (pwm > 0)
    {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, pwm);
    }
    else if (pwm < 0)
    {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, -pwm);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 0);
    }
    else
    {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 0);
    }
}


/* =========================================================
 * MOTOR RL
 * TIM5 CH3 = RPWM
 * TIM5 CH4 = LPWM
 * Positive PWM = Forward
 * ========================================================= */
void Motor_RL(int pwm)
{
    if (pwm > PWM_MAX)
        pwm = PWM_MAX;

    if (pwm < -PWM_MAX)
        pwm = -PWM_MAX;

    if (pwm > 0)
    {
        __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_3, pwm);
        __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_4, 0);
    }
    else if (pwm < 0)
    {
        __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_3, 0);
        __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_4, -pwm);
    }
    else
    {
        __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_3, 0);
        __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_4, 0);
    }
}


/* =========================================================
 * MOTOR RR
 * TIM12 CH1 = RPWM
 * TIM12 CH2 = LPWM
 * Positive PWM = Forward
 * ========================================================= */
void Motor_RR(int pwm)
{
    if (pwm > PWM_MAX)
        pwm = PWM_MAX;

    if (pwm < -PWM_MAX)
        pwm = -PWM_MAX;

    if (pwm > 0)
    {
        __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_1, 0);
        __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, pwm);
    }
    else if (pwm < 0)
    {
        __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_1, -pwm);
        __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, 0);
    }
    else
    {
        __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_1, 0);
        __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, 0);
    }
}


/* =========================================================
 * STOP ALL MOTORS
 * ========================================================= */
void Motor_Stop_All(void)
{
    Motor_FL(0);
    Motor_FR(0);
    Motor_RL(0);
    Motor_RR(0);
}
void Encoder_Update(void)
{
    int32_t current_FL;
    int32_t current_FR;
    int32_t current_RL;
    int32_t current_RR;

    current_FL = (int32_t)__HAL_TIM_GET_COUNTER(&htim2);
    current_FR = (int32_t)__HAL_TIM_GET_COUNTER(&htim3);
    current_RL = (int32_t)__HAL_TIM_GET_COUNTER(&htim4);
    current_RR = (int32_t)__HAL_TIM_GET_COUNTER(&htim8);

    encoder_FL_delta = (int32_t)(int16_t)(current_FL - encoder_FL_previous);
    encoder_FR_delta = (int32_t)(int16_t)(current_FR - encoder_FR_previous);
    encoder_RL_delta = (int32_t)(int16_t)(current_RL - encoder_RL_previous);
    encoder_RR_delta = (int32_t)(int16_t)(current_RR - encoder_RR_previous);

    /* Dao chieu dau encoder 2 banh ben trai */
    encoder_FL_delta = -encoder_FL_delta;
    encoder_RL_delta = -encoder_RL_delta;

    encoder_FL_previous = current_FL;
    encoder_FR_previous = current_FR;
    encoder_RL_previous = current_RL;
    encoder_RR_previous = current_RR;

    speed_FL = encoder_FL_delta;
    speed_FR = encoder_FR_delta;
    speed_RL = encoder_RL_delta;
    speed_RR = encoder_RR_delta;
}
float PID_Update(PID_Controller *pid, float target, float actual)
{
    float error;
    float derivative;
    float correction;

    const float dt = CONTROL_PERIOD_MS / 1000.0f;

    /* Sai số tốc độ */
    error = target - actual;

    /* Thành phần I */
    pid->integral += error * dt;

    /* Giới hạn tích phân để chống integral windup */
    if (pid->integral > PID_INTEGRAL_MAX)
    {
        pid->integral = PID_INTEGRAL_MAX;
    }

    if (pid->integral < -PID_INTEGRAL_MAX)
    {
        pid->integral = -PID_INTEGRAL_MAX;
    }

    /* Thành phần D */
    derivative = (error - pid->previous_error) / dt;

    /* Tính PID correction */
    correction =
        (pid->Kp * error)
        + (pid->Ki * pid->integral)
        + (pid->Kd * derivative);

    /* Lưu sai số cho chu kỳ tiếp theo */
    pid->previous_error = error;

    return correction;
}
void Motor_PID_Update(void)
{
    float corr_FL, corr_FR, corr_RL, corr_RR;
    float heading_correction;
    float out_FL, out_FR, out_RL, out_RR;

    if (target_FL == 0.0f && target_FR == 0.0f &&
        target_RL == 0.0f && target_RR == 0.0f)
    {
        Motor_Stop_All();
        return;
    }

    corr_FL = PID_Update(&pid_FL, fabsf(target_FL), fabsf((float)speed_FL));
    corr_FR = PID_Update(&pid_FR, fabsf(target_FR), fabsf((float)speed_FR));
    corr_RL = PID_Update(&pid_RL, fabsf(target_RL), fabsf((float)speed_RL));
    corr_RR = PID_Update(&pid_RR, fabsf(target_RR), fabsf((float)speed_RR));

    /* MPU6050 chi sua huong nho, khong thay the encoder PID. */
    heading_correction = Heading_Correction() * HEADING_LEFT_RIGHT_SIGN;
    corr_FL += heading_correction;
    corr_RL += heading_correction;
    corr_FR -= heading_correction;
    corr_RR -= heading_correction;

    corr_FL = fminf(fmaxf(corr_FL, -PID_OUTPUT_MAX), PID_OUTPUT_MAX);
    corr_FR = fminf(fmaxf(corr_FR, -PID_OUTPUT_MAX), PID_OUTPUT_MAX);
    corr_RL = fminf(fmaxf(corr_RL, -PID_OUTPUT_MAX), PID_OUTPUT_MAX);
    corr_RR = fminf(fmaxf(corr_RR, -PID_OUTPUT_MAX), PID_OUTPUT_MAX);

    out_FL = ((float)PWM_FF_FL * motion_ff_scale) + corr_FL;
    out_FR = ((float)PWM_FF_FR * motion_ff_scale) + corr_FR;
    out_RL = ((float)PWM_FF_RL * motion_ff_scale) + corr_RL;
    out_RR = ((float)PWM_FF_RR * motion_ff_scale) + corr_RR;

    out_FL = fminf(fmaxf(out_FL, 0.0f), (float)PWM_MAX);
    out_FR = fminf(fmaxf(out_FR, 0.0f), (float)PWM_MAX);
    out_RL = fminf(fmaxf(out_RL, 0.0f), (float)PWM_MAX);
    out_RR = fminf(fmaxf(out_RR, 0.0f), (float)PWM_MAX);

    pwm_debug_FL = (int16_t)out_FL;
    pwm_debug_FR = (int16_t)out_FR;
    pwm_debug_RL = (int16_t)out_RL;
    pwm_debug_RR = (int16_t)out_RR;

    if (target_FL > 0.0f) Motor_FL((int)out_FL);
    else if (target_FL < 0.0f) Motor_FL(-(int)out_FL);
    else Motor_FL(0);

    if (target_FR > 0.0f) Motor_FR((int)out_FR);
    else if (target_FR < 0.0f) Motor_FR(-(int)out_FR);
    else Motor_FR(0);

    if (target_RL > 0.0f) Motor_RL((int)out_RL);
    else if (target_RL < 0.0f) Motor_RL(-(int)out_RL);
    else Motor_RL(0);

    if (target_RR > 0.0f) Motor_RR((int)out_RR);
    else if (target_RR < 0.0f) Motor_RR(-(int)out_RR);
    else Motor_RR(0);
}
void Robot_Forward(void)
{
    target_FL = TARGET_COUNT_100MS;
    target_FR = TARGET_COUNT_100MS;
    target_RL = TARGET_COUNT_100MS;
    target_RR = TARGET_COUNT_100MS;
}

void Robot_Backward(void)
{
    target_FL = -TARGET_COUNT_100MS * STRAIGHT_LEFT_TRIM * CAL_FL;
    target_FR = -TARGET_COUNT_100MS * STRAIGHT_RIGHT_TRIM * CAL_FR;
    target_RL = -TARGET_COUNT_100MS * STRAIGHT_LEFT_TRIM * CAL_RL;
    target_RR = -TARGET_COUNT_100MS * STRAIGHT_RIGHT_TRIM * CAL_RR;
}

void Robot_Left(void)
{
    target_FL = -TARGET_COUNT_100MS;
    target_FR = TARGET_COUNT_100MS;
    target_RL = -TARGET_COUNT_100MS;
    target_RR = TARGET_COUNT_100MS;
}

void Robot_Right(void)
{
    target_FL = TARGET_COUNT_100MS;
    target_FR = -TARGET_COUNT_100MS;
    target_RL = TARGET_COUNT_100MS;
    target_RR = -TARGET_COUNT_100MS;
}

void Robot_Stop(void)
{
    target_FL = 0.0f;
    target_FR = 0.0f;
    target_RL = 0.0f;
    target_RR = 0.0f;

    pid_FL.integral = 0.0f;
    pid_FR.integral = 0.0f;
    pid_RL.integral = 0.0f;
    pid_RR.integral = 0.0f;

    pid_FL.previous_error = 0.0f;
    pid_FR.previous_error = 0.0f;
    pid_RL.previous_error = 0.0f;
    pid_RR.previous_error = 0.0f;

    Motor_Stop_All();
}
static void Delay_us(uint32_t us)
{
    uint32_t start;
    uint32_t ticks;

    start = DWT->CYCCNT;
    ticks = (HAL_RCC_GetHCLKFreq() / 1000000U) * us;

    while ((DWT->CYCCNT - start) < ticks)
    {
    }
}


float HCSR04_Read(GPIO_TypeDef *TRIG_PORT,
                  uint16_t TRIG_PIN,
                  GPIO_TypeDef *ECHO_PORT,
                  uint16_t ECHO_PIN)
{
    uint32_t start;
    uint32_t timeout_ticks;
    uint32_t echo_ticks;
    uint32_t pulse_us;
    uint32_t hclk_mhz;

    hclk_mhz = HAL_RCC_GetHCLKFreq() / 1000000U;

    /*
     * Trigger LOW
     */
    HAL_GPIO_WritePin(
        TRIG_PORT,
        TRIG_PIN,
        GPIO_PIN_RESET
    );

    Delay_us(2);

    /*
     * Trigger HIGH 10 us
     */
    HAL_GPIO_WritePin(
        TRIG_PORT,
        TRIG_PIN,
        GPIO_PIN_SET
    );

    Delay_us(10);

    /*
     * Trigger LOW
     */
    HAL_GPIO_WritePin(
        TRIG_PORT,
        TRIG_PIN,
        GPIO_PIN_RESET
    );

    /*
     * Timeout 6 ms.
     *
     * Robot chỉ cần phát hiện vật cản gần,
     * nên không cần chờ tới 40 ms.
     */
    timeout_ticks = hclk_mhz * 6000U;

    /*
     * Wait ECHO HIGH
     */
    start = DWT->CYCCNT;

    while (
        HAL_GPIO_ReadPin(
            ECHO_PORT,
            ECHO_PIN
        ) == GPIO_PIN_RESET
    )
    {
        if ((DWT->CYCCNT - start) > timeout_ticks)
        {
            return 999.0f;
        }
    }

    /*
     * Start measuring ECHO HIGH
     */
    start = DWT->CYCCNT;

    while (
        HAL_GPIO_ReadPin(
            ECHO_PORT,
            ECHO_PIN
        ) == GPIO_PIN_SET
    )
    {
        if ((DWT->CYCCNT - start) > timeout_ticks)
        {
            return 999.0f;
        }
    }

    echo_ticks = DWT->CYCCNT - start;

    pulse_us = echo_ticks / hclk_mhz;

    /*
     * Distance(cm) = pulse_us / 58
     */
    return ((float)pulse_us / 58.0f);
}
void HCSR04_Update(void)
{
    /*
     * FRONT
     */
    distance_front =
        HCSR04_Read(
            GPIOD,
            GPIO_PIN_0,
            GPIOD,
            GPIO_PIN_1
        );

    /*
     * RIGHT
     */
    distance_right =
        HCSR04_Read(
            GPIOD,
            GPIO_PIN_4,
            GPIOD,
            GPIO_PIN_5
        );

    /*
     * LEFT
     */
    distance_left =
        HCSR04_Read(
            GPIOD,
            GPIO_PIN_6,
            GPIOD,
            GPIO_PIN_7
        );
}float Normalize_Angle(float angle)
{
    while (angle > 180.0f)
        angle -= 360.0f;

    while (angle < -180.0f)
        angle += 360.0f;

    return angle;
}

void MPU6050_Init(void)
{
    uint8_t data;
    uint8_t who_am_i = 0U;
    uint8_t raw_data[2];
    int32_t gyro_sum = 0;

    if (HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, MPU6050_REG_WHO_AM_I,
                         I2C_MEMADD_SIZE_8BIT, &who_am_i, 1, 100) != HAL_OK)
    {
        mpu6050_ready = 0U;
        return;
    }

    if ((who_am_i != 0x68U) && (who_am_i != 0x69U))
    {
        mpu6050_ready = 0U;
        return;
    }

    data = 0x00U;
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, MPU6050_REG_PWR_MGMT_1,
                      I2C_MEMADD_SIZE_8BIT, &data, 1, 100);

    data = 0x04U;
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, MPU6050_REG_SMPLRT_DIV,
                      I2C_MEMADD_SIZE_8BIT, &data, 1, 100);

    data = 0x03U;
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, MPU6050_REG_CONFIG,
                      I2C_MEMADD_SIZE_8BIT, &data, 1, 100);

    data = 0x00U;
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, MPU6050_REG_GYRO_CONFIG,
                      I2C_MEMADD_SIZE_8BIT, &data, 1, 100);

    data = 0x00U;
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, MPU6050_REG_ACCEL_CONFIG,
                      I2C_MEMADD_SIZE_8BIT, &data, 1, 100);

    HAL_Delay(100);

    for (uint32_t i = 0U; i < MPU6050_CALIBRATION_SAMPLES; i++)
    {
        if (HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, MPU6050_REG_GYRO_ZOUT_H,
                             I2C_MEMADD_SIZE_8BIT, raw_data, 2, 100) != HAL_OK)
        {
            mpu6050_ready = 0U;
            return;
        }

        gyro_sum += (int16_t)(((uint16_t)raw_data[0] << 8) | raw_data[1]);
        HAL_Delay(2);
    }

    gyro_z_bias_dps = ((float)gyro_sum / (float)MPU6050_CALIBRATION_SAMPLES)
                      / MPU6050_GYRO_SENSITIVITY;

    yaw_deg = 0.0f;
    heading_target_deg = 0.0f;
    mpu6050_ready = 1U;
}

void MPU6050_Update(void)
{
    uint8_t raw_data[2];
    int16_t raw_gyro_z;
    float gyro_z_dps;
    float dt;
    uint32_t now;

    if (!mpu6050_ready)
        return;

    now = HAL_GetTick();
    dt = (float)(now - last_imu_time) / 1000.0f;
    last_imu_time = now;

    if ((dt <= 0.0f) || (dt > 0.5f))
        return;

    if (HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, MPU6050_REG_GYRO_ZOUT_H,
                         I2C_MEMADD_SIZE_8BIT, raw_data, 2, 100) != HAL_OK)
    {
        return;
    }

    raw_gyro_z = (int16_t)(((uint16_t)raw_data[0] << 8) | raw_data[1]);
    gyro_z_dps = ((float)raw_gyro_z / MPU6050_GYRO_SENSITIVITY) - gyro_z_bias_dps;

    if (fabsf(gyro_z_dps) < 0.5f)
        gyro_z_dps = 0.0f;

    yaw_deg = Normalize_Angle(yaw_deg + gyro_z_dps * dt);
}

void MPU6050_Set_Heading_Hold(Robot_Command_t command)
{
    if (!mpu6050_ready)
        return;

    if ((command == ROBOT_FORWARD) || (command == ROBOT_BACKWARD))
    {
        heading_target_deg = yaw_deg;
        heading_hold_enabled = 1U;
    }
    else
    {
        heading_hold_enabled = 0U;
    }
}

float Heading_Correction(void)
{
    float error;
    float correction;

    if (!mpu6050_ready || !heading_hold_enabled)
        return 0.0f;

    error = Normalize_Angle(heading_target_deg - yaw_deg);

    if (fabsf(error) <= HEADING_DEADBAND_DEG)
        return 0.0f;

    correction = HEADING_KP * error;

    if (correction > HEADING_MAX_CORRECTION)
        correction = HEADING_MAX_CORRECTION;

    if (correction < -HEADING_MAX_CORRECTION)
        correction = -HEADING_MAX_CORRECTION;

    return correction;
}

void Delivery_Update(void)
{
    uint32_t now = HAL_GetTick();
    Target_t required_target = delivery_target;

    delivery_command = ROBOT_STOP;

    if (delivery_state == DELIVERY_DONE)
        return;

    if (delivery_state == DELIVERY_SEARCH_FAILED)
    {
        delivery_command = ROBOT_STOP;
        return;
    }

    if (delivery_state == DELIVERY_WAIT_B)
    {
        delivery_command = ROBOT_STOP;

        if ((now - delivery_wait_start) >= DELIVERY_WAIT_MS)
        {
            /* B is reached: after the 10 s wait, physically turn around 180°
             * before starting the return search for A. */
            delivery_state = DELIVERY_RETURN_TURN;
            delivery_target = TARGET_A;
            ai_target = TARGET_NONE;
            target_seen_once = 0U;
            target_visible_now = 0U;
            delivery_return_turn_start = now;
            delivery_command = ROBOT_STOP;
            heading_hold_enabled = 0U;
            ESP32_Send_Event("RETURN");
        }
        return;
    }

    if (delivery_state == DELIVERY_RETURN_TURN)
    {
        /* Dedicated 180-degree return turn. This is part of DELIVERY, not
         * obstacle avoidance, so HC-SR04 logic cannot alter the turn. */
        delivery_command = ROBOT_STOP;
        heading_hold_enabled = 0U;
        motion_ff_scale = AVOID_TURN_FF;

        /* Fixed-time in-place turn: approximately 180 degrees at the
         * calibrated turn speed. Keep this timing independent from
         * AVOID_TURN_TIME_MS used by obstacle avoidance. */
        target_FL = -AVOID_TURN_TARGET;
        target_FR =  AVOID_TURN_TARGET;
        target_RL = -AVOID_TURN_TARGET;
        target_RR =  AVOID_TURN_TARGET;

        if ((now - delivery_return_turn_start) >= DELIVERY_RETURN_TURN_TIME_MS)
        {
            Robot_Stop();
            motion_ff_scale = 1.0f;
            heading_hold_enabled = 0U;
            delivery_state = DELIVERY_GO_TO_A;
            delivery_target = TARGET_A;
            ai_target = TARGET_NONE;
            target_seen_once = 0U;
            target_visible_now = 0U;
            last_target_time = now;
            target_lost_start = now;
            delivery_command = ROBOT_FORWARD;
            return;
        }

        return;
    }

    if (delivery_state == DELIVERY_GO_TO_B)
    {
        if ((ai_target == required_target) &&
            (target_visible_now ||
             ((now - last_target_time) < TARGET_LOST_TIMEOUT_MS)))
        {
            target_seen_once = 1U;
            delivery_state = DELIVERY_APPROACH_B;
            target_lost_start = now;
        }
        else if (target_seen_once &&
                 ((now - last_target_time) >= TARGET_LOST_TIMEOUT_MS))
        {
            delivery_state = DELIVERY_SEARCH_TARGET;
        }
    }
    else if (delivery_state == DELIVERY_GO_TO_A)
    {
        if ((ai_target == required_target) &&
            (target_visible_now ||
             ((now - last_target_time) < TARGET_LOST_TIMEOUT_MS)))
        {
            target_seen_once = 1U;
            delivery_state = DELIVERY_APPROACH_A;
            target_lost_start = now;
        }
        else if (target_seen_once &&
                 ((now - last_target_time) >= TARGET_LOST_TIMEOUT_MS))
        {
            delivery_state = DELIVERY_SEARCH_TARGET;
        }
    }

    if (delivery_state == DELIVERY_APPROACH_B)
    {
        if (ai_target == TARGET_B)
        {
            target_lost_start = now;
        }
        else if ((now - target_lost_start) >= TARGET_LOST_TIMEOUT_MS)
        {
            delivery_state = DELIVERY_SEARCH_TARGET;
            delivery_command = ROBOT_STOP;
            return;
        }

        if (distance_front <= DELIVERY_STOP_DISTANCE_CM)
        {
            delivery_state = DELIVERY_WAIT_B;
            delivery_wait_start = now;
            delivery_command = ROBOT_STOP;
            ESP32_Send_Event("B_REACHED");
            return;
        }

        delivery_command = ROBOT_FORWARD;
        return;
    }

    if (delivery_state == DELIVERY_APPROACH_A)
    {
        if (ai_target == TARGET_A)
        {
            target_lost_start = now;
        }
        else if ((now - target_lost_start) >= TARGET_LOST_TIMEOUT_MS)
        {
            delivery_state = DELIVERY_SEARCH_TARGET;
            delivery_command = ROBOT_STOP;
            return;
        }

        if (distance_front <= DELIVERY_STOP_DISTANCE_CM)
        {
            delivery_state = DELIVERY_DONE;
            delivery_command = ROBOT_STOP;
            ESP32_Send_Event("A_REACHED");
            ESP32_Send_Event("DONE");
            return;
        }

        delivery_command = ROBOT_FORWARD;
        return;
    }

    if (delivery_state == DELIVERY_SEARCH_TARGET)
    {
        search_step_count = 0U;
        search_direction = 1;
        search_start_yaw = yaw_deg;
        search_rotate_start = now;
        delivery_command = ROBOT_STOP;
        delivery_state = DELIVERY_SEARCH_ROTATE;
        return;
    }

    if (delivery_state == DELIVERY_SEARCH_ROTATE)
    {
        float turned = fabsf(Normalize_Angle(yaw_deg - search_start_yaw));

        delivery_command = (search_direction > 0) ? ROBOT_LEFT : ROBOT_RIGHT;

        if ((required_target != TARGET_NONE) &&
            (ai_target == required_target) &&
            (target_visible_now ||
             ((now - last_target_time) < TARGET_LOST_TIMEOUT_MS)))
        {
            if (required_target == TARGET_B)
                delivery_state = DELIVERY_APPROACH_B;
            else
                delivery_state = DELIVERY_APPROACH_A;
            target_lost_start = now;
            delivery_command = ROBOT_FORWARD;
            return;
        }

        if ((turned >= SEARCH_STEP_DEG) ||
            ((now - search_rotate_start) >= SEARCH_STEP_TIME_MS))
        {
            delivery_command = ROBOT_STOP;
            search_confirm_start = now;
            delivery_state = DELIVERY_SEARCH_CONFIRM;
        }
        return;
    }

    if (delivery_state == DELIVERY_SEARCH_CONFIRM)
    {
        delivery_command = ROBOT_STOP;

        if ((required_target != TARGET_NONE) &&
            (ai_target == required_target) &&
            (target_visible_now ||
             ((now - last_target_time) < TARGET_LOST_TIMEOUT_MS)))
        {
            if (required_target == TARGET_B)
                delivery_state = DELIVERY_APPROACH_B;
            else
                delivery_state = DELIVERY_APPROACH_A;
            target_lost_start = now;
            delivery_command = ROBOT_FORWARD;
            return;
        }

        if ((now - search_confirm_start) >= SEARCH_CAPTURE_WAIT_MS)
        {
            search_step_count++;

            if (search_step_count >= SEARCH_MAX_STEPS)
            {
                delivery_state = DELIVERY_SEARCH_FAILED;
                ai_target = TARGET_NONE;
                delivery_command = ROBOT_STOP;
                ESP32_Send_Event("SEARCH_FAILED");
                return;
            }

            search_start_yaw = yaw_deg;
            search_rotate_start = now;
            delivery_state = DELIVERY_SEARCH_ROTATE;
        }
        return;
    }

    if ((delivery_state == DELIVERY_GO_TO_B) ||
        (delivery_state == DELIVERY_GO_TO_A))
    {
        delivery_command = robot_command;
    }
}

void Obstacle_Avoidance_Update(void)
{
    /* Fixed-time repeated avoidance: turn 1.3 s -> straight 2 s -> reverse turn 1.3 s -> re-check HC-SR04. */
    typedef enum { AVOID_NORMAL = 0, AVOID_TURN_OUT, AVOID_PASS, AVOID_TURN_BACK, AVOID_RECHECK_WAIT, AVOID_RECHECK, AVOID_REVERSE } Avoid_Phase_t;
    static Avoid_Phase_t phase = AVOID_NORMAL;
    static int8_t turn_direction = 0;       /* +1 = left, -1 = right */
    static uint32_t turn_start_time = 0U;
    static uint32_t pass_start_time = 0U;
    static uint32_t recheck_wait_start_time = 0U;
    static uint32_t search_turn_start_time = 0U;
    static int8_t search_turn_direction = 1;
    static float reverse_distance_accumulated = 0.0f;
    static Robot_Command_t last_heading_command = ROBOT_STOP;

    uint32_t now = HAL_GetTick();
    uint8_t target_approach =
        ((delivery_state == DELIVERY_APPROACH_A) ||
         (delivery_state == DELIVERY_APPROACH_B)) &&
        ((delivery_state == DELIVERY_APPROACH_A && ai_target == TARGET_A) ||
         (delivery_state == DELIVERY_APPROACH_B && ai_target == TARGET_B)) &&
        (target_visible_now ||
         ((now - last_target_time) < TARGET_LOST_TIMEOUT_MS));
    /* Delivery wait states have absolute priority: after A/B is reached,
       keep the robot stopped for the configured 10 s and do not let the
       25 cm obstacle logic override the delivery stop. */
    if ((delivery_state == DELIVERY_WAIT_B) ||
        (delivery_state == DELIVERY_DONE))
    {
        motion_ff_scale = 1.0f;
        heading_hold_enabled = 0U;
        Robot_Stop();
        return;
    }

    if (delivery_state == DELIVERY_RETURN_TURN)
    {
        /* Delivery_Update() owns the 180-degree return turn. Obstacle
         * avoidance must not modify motor targets or steering during it. */
        return;
    }

    uint8_t front_blocked = (distance_front <= OBSTACLE_DISTANCE_CM);
    uint8_t left_blocked  = (distance_left  <= OBSTACLE_DISTANCE_CM);
    uint8_t right_blocked = (distance_right <= OBSTACLE_DISTANCE_CM);
    float average_delta;

    if (phase == AVOID_NORMAL)
    {
        motion_ff_scale = 1.0f;

        /*
         * DELIVERY TARGET PRIORITY:
         * When OpenAI/ESP32-CAM has visually confirmed the current target
         * (A or B), the front object is treated as the delivery target
         * while approaching it. HC-SR04 25 cm remains the obstacle safety
         * threshold for normal navigation, but it must not override the
         * 15 cm delivery-stop threshold.
         *
         * Therefore:
         *   target confirmed + distance > 15 cm -> keep approaching
         *   target confirmed + distance <= 15 cm -> Delivery_Update() has
         *                                             already commanded STOP
         *   target not confirmed + distance <= 25 cm -> obstacle avoidance
         */
        if (target_approach && (distance_front > DELIVERY_STOP_DISTANCE_CM))
        {
            if (!heading_hold_enabled)
                MPU6050_Set_Heading_Hold(ROBOT_FORWARD);
            Robot_Forward();
            return;
        }

        /* Delivery_Update() has priority at the 15 cm target-stop point. */
        if (target_approach && (distance_front <= DELIVERY_STOP_DISTANCE_CM))
        {
            heading_hold_enabled = 0U;
            Robot_Stop();
            return;
        }

        if (front_blocked)
        {
            if (left_blocked && right_blocked)
            {
                heading_hold_enabled = 0U;
                reverse_distance_accumulated = 0.0f;
                phase = AVOID_REVERSE;
                Robot_Backward();
                return;
            }

            /* Choose the side with more free space. */
            if (!left_blocked && !right_blocked)
                turn_direction = (distance_left >= distance_right) ? 1 : -1;
            else if (!left_blocked)
                turn_direction = 1;
            else
                turn_direction = -1;

            /* MPU6050 is not used to control the turn angle. */
            heading_hold_enabled = 0U;
            turn_start_time = now;
            motion_ff_scale = AVOID_TURN_FF;
            phase = AVOID_TURN_OUT;
            Robot_Stop();
            return;
        }

        /* Keep the existing side-centering behavior. */
        if (left_blocked && right_blocked)
        {
            float side_error = distance_left - distance_right;
            if (fabsf(side_error) <= SIDE_BALANCE_TOLERANCE_CM)
            {
                if (!heading_hold_enabled)
                    MPU6050_Set_Heading_Hold(ROBOT_FORWARD);
                Robot_Forward();
                return;
            }
            heading_hold_enabled = 0U;
            if (side_error > 0.0f) Robot_Left();
            else Robot_Right();
            return;
        }

        if (left_blocked != right_blocked)
        {
            if (!heading_hold_enabled)
                MPU6050_Set_Heading_Hold(ROBOT_FORWARD);
            Robot_Forward();
            return;
        }

        /* All clear: AI command controls the robot.
         * Do not refresh the heading target every control cycle; that would
         * make the target follow yaw and would prevent heading correction. */
        if (robot_command != last_heading_command)
        {
            MPU6050_Set_Heading_Hold(robot_command);
            last_heading_command = robot_command;
        }
        switch (robot_command)
        {
            case ROBOT_FORWARD:  Robot_Forward();  break;
            case ROBOT_BACKWARD: Robot_Backward(); break;
            case ROBOT_LEFT:     Robot_Left();     break;
            case ROBOT_RIGHT:    Robot_Right();    break;
            case ROBOT_STOP:
            default:             Robot_Stop();     break;
        }
        return;
    }

    if (phase == AVOID_TURN_OUT)
    {
        motion_ff_scale = AVOID_TURN_FF;

        if (turn_direction > 0)
        {
            target_FL = -AVOID_TURN_TARGET; target_FR = AVOID_TURN_TARGET;
            target_RL = -AVOID_TURN_TARGET; target_RR = AVOID_TURN_TARGET;
        }
        else
        {
            target_FL = AVOID_TURN_TARGET; target_FR = -AVOID_TURN_TARGET;
            target_RL = AVOID_TURN_TARGET; target_RR = -AVOID_TURN_TARGET;
        }

        /* The fixed time itself is the completion condition. */
        if ((now - turn_start_time) >= AVOID_TURN_TIME_MS)
        {
            Robot_Stop();
            motion_ff_scale = 1.0f;
            /* Capture the actual post-turn yaw as the new straight heading. */
            MPU6050_Set_Heading_Hold(ROBOT_FORWARD);
            pass_start_time = now;
            phase = AVOID_PASS;
            Robot_Forward();
        }
        return;
    }

    if (phase == AVOID_PASS)
    {
        /* SAFETY OVERRIDE: the 2 s pass is a maximum, not unconditional.
         * If a new obstacle appears in front, stop immediately and choose
         * the currently wider/free side for a NEW avoidance cycle. */
        if (front_blocked)
        {
            Robot_Stop();
            heading_hold_enabled = 0U;
            motion_ff_scale = 1.0f;

            if (left_blocked && right_blocked)
            {
                reverse_distance_accumulated = 0.0f;
                phase = AVOID_REVERSE;
                Robot_Backward();
                return;
            }

            if (!left_blocked && !right_blocked)
                turn_direction = (distance_left >= distance_right) ? 1 : -1;
            else if (!left_blocked)
                turn_direction = 1;
            else
                turn_direction = -1;

            turn_start_time = now;
            phase = AVOID_TURN_OUT;
            motion_ff_scale = AVOID_TURN_FF;
            Robot_Stop();
            return;
        }

        motion_ff_scale = 1.0f;
        /* Heading target was captured once when this phase started. */
        Robot_Forward();

        if ((now - pass_start_time) >= AVOID_PASS_TIME_MS)
        {
            heading_hold_enabled = 0U;
            turn_start_time = now;
            phase = AVOID_TURN_BACK;
            motion_ff_scale = AVOID_TURN_FF;
            Robot_Stop();
        }
        return;
    }

    if (phase == AVOID_TURN_BACK)
    {
        motion_ff_scale = AVOID_TURN_FF;

        /* Exactly the opposite turn, for exactly the same duration. */
        if (turn_direction > 0)
        {
            target_FL = AVOID_TURN_TARGET;  target_FR = -AVOID_TURN_TARGET;
            target_RL = AVOID_TURN_TARGET;  target_RR = -AVOID_TURN_TARGET;
        }
        else
        {
            target_FL = -AVOID_TURN_TARGET; target_FR = AVOID_TURN_TARGET;
            target_RL = -AVOID_TURN_TARGET; target_RR = AVOID_TURN_TARGET;
        }

        if ((now - turn_start_time) >= AVOID_TURN_TIME_MS)
        {
            Robot_Stop();
            motion_ff_scale = 1.0f;
            heading_hold_enabled = 0U;
            last_heading_command = ROBOT_STOP;
            turn_direction = 0;

            /* Search direction is selected from the wider side when the
             * 3 s recheck wait expires; do not force a fixed left turn. */

            /* After finishing the avoidance manoeuvre, do not immediately
             * continue forward. Start a dedicated target reacquisition cycle:
             * STOP 3 s -> TURN 1.3 s -> STOP 3 s -> TURN 1.3 s -> ...
             * until the current delivery target (A or B) is detected again.
             * This is non-blocking: UART, AI messages and HC-SR04 continue
             * to be serviced by the main loop. */
            recheck_wait_start_time = now;
            phase = AVOID_RECHECK_WAIT;
            /* Keep the last confirmed delivery target. A target may be
             * temporarily invisible while the robot is turning. */
            target_visible_now = 0U;
        }
        return;
    }

    if (phase == AVOID_RECHECK_WAIT)
    {
        motion_ff_scale = 1.0f;
        heading_hold_enabled = 0U;
        Robot_Stop();

        /* If the current delivery target is still within the target-hold
         * window, do not rotate. The AI may return TARGET:NONE for one or
         * more frames while the camera view is changing. */
        if ((delivery_target != TARGET_NONE) &&
            (ai_target == delivery_target) &&
            ((target_visible_now != 0U) ||
             ((now - last_target_time) < TARGET_LOST_TIMEOUT_MS)))
        {
            if (delivery_target == TARGET_A)
                delivery_state = DELIVERY_APPROACH_A;
            else
                delivery_state = DELIVERY_APPROACH_B;

            target_seen_once = 1U;
            target_lost_start = now;
            phase = AVOID_NORMAL;
            delivery_command = ROBOT_FORWARD;
            return;
        }

        /* Wait 3 s before each search rotation. When a search turn is
         * needed, choose the currently wider/free side instead of using a
         * fixed left direction. */
        if ((now - recheck_wait_start_time) >= AVOID_RECHECK_WAIT_MS)
        {
            if (!left_blocked && !right_blocked)
                search_turn_direction = (distance_left >= distance_right) ? 1 : -1;
            else if (!left_blocked)
                search_turn_direction = 1;
            else if (!right_blocked)
                search_turn_direction = -1;
            else
                search_turn_direction = (distance_left >= distance_right) ? 1 : -1;

            search_turn_start_time = now;
            motion_ff_scale = AVOID_TURN_FF;
            heading_hold_enabled = 0U;
            phase = AVOID_RECHECK;
        }
        return;
    }

    if (phase == AVOID_RECHECK)
    {
        motion_ff_scale = AVOID_TURN_FF;
        heading_hold_enabled = 0U;

        /* Rotate in place for 1.3 s to let ESP32-CAM/AI acquire A or B.
         * Alternate direction on every search turn to scan both sides. */
        if (search_turn_direction > 0)
        {
            target_FL = -AVOID_TURN_TARGET; target_FR = AVOID_TURN_TARGET;
            target_RL = -AVOID_TURN_TARGET; target_RR = AVOID_TURN_TARGET;
        }
        else
        {
            target_FL = AVOID_TURN_TARGET; target_FR = -AVOID_TURN_TARGET;
            target_RL = AVOID_TURN_TARGET; target_RR = -AVOID_TURN_TARGET;
        }

        /* Accept the current delivery target while it is still valid.
         * TARGET:NONE is treated as temporary camera loss, not an immediate
         * loss of the delivery target. */
        if ((delivery_target != TARGET_NONE) &&
            (ai_target == delivery_target) &&
            ((target_visible_now != 0U) ||
             ((now - last_target_time) < TARGET_LOST_TIMEOUT_MS)))
        {
            Robot_Stop();
            motion_ff_scale = 1.0f;

            if (delivery_target == TARGET_A)
                delivery_state = DELIVERY_APPROACH_A;
            else
                delivery_state = DELIVERY_APPROACH_B;

            target_seen_once = 1U;
            target_lost_start = now;
            phase = AVOID_NORMAL;
            delivery_command = ROBOT_FORWARD;
            return;
        }

        if ((now - search_turn_start_time) >= AVOID_SEARCH_TURN_TIME_MS)
        {
            Robot_Stop();
            motion_ff_scale = 1.0f;
            heading_hold_enabled = 0U;

            /* No target yet: stop another 3 s, then reevaluate which side
             * currently has more free space before the next search turn. */
            recheck_wait_start_time = now;
            phase = AVOID_RECHECK_WAIT;
        }
        return;
    }

    if (phase == AVOID_REVERSE)
    {
        motion_ff_scale = 1.0f;
        Robot_Backward();

        average_delta =
            (fabsf((float)encoder_FL_delta) + fabsf((float)encoder_FR_delta) +
             fabsf((float)encoder_RL_delta) + fabsf((float)encoder_RR_delta)) / 4.0f;
        reverse_distance_accumulated += average_delta;

        if (reverse_distance_accumulated >= REVERSE_STEP_COUNTS)
        {
            reverse_distance_accumulated = 0.0f;
            heading_hold_enabled = 0U;
            phase = AVOID_NORMAL;
            motion_ff_scale = 1.0f;
            Robot_Stop();
        }
        return;
    }
}


void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
        if (esp32_rx_byte == '\n')
        {
            esp32_rx_buffer[esp32_rx_index] = '\0';

            if (!esp32_command_ready)
            {
                memcpy(esp32_command_pending,
                       esp32_rx_buffer,
                       ESP32_RX_BUFFER_SIZE);
                esp32_command_ready = 1U;
            }

            esp32_rx_index = 0U;
        }
        else
        {
            if (esp32_rx_index < (sizeof(esp32_rx_buffer) - 1U))
            {
                esp32_rx_buffer[esp32_rx_index++] = (char)esp32_rx_byte;
            }
            else
            {
                esp32_rx_index = 0U;
            }
        }

        /* Keep USART3 reception continuous. */
        HAL_UART_Receive_IT(&huart3, &esp32_rx_byte, 1);
    }
}
void ESP32_Process_Command(char *command)
{
    char *target_ptr;
    char *command_ptr;
    char *seq_ptr;

    if (command == NULL)
        return;

    command[strcspn(command, "\r\n")] = '\0';

    seq_ptr = strstr(command, "SEQ:");

    if (seq_ptr != NULL)
    {
        esp32_last_sequence = (uint32_t)strtoul(seq_ptr + 4, NULL, 10);
        ESP32_Send_ACK(esp32_last_sequence);
    }

    target_ptr = strstr(command, "TARGET:");
    command_ptr = strstr(command, "COMMAND:");

    if (target_ptr != NULL)
    {
        target_ptr += 7;

        if (strncmp(target_ptr, "A", 1) == 0)
        {
            ai_target = TARGET_A;
            target_seen_once = 1U;
            target_visible_now = 1U;
            last_target_time = HAL_GetTick();
        }
        else if (strncmp(target_ptr, "B", 1) == 0)
        {
            ai_target = TARGET_B;
            target_seen_once = 1U;
            target_visible_now = 1U;
            last_target_time = HAL_GetTick();
        }
        else if (strncmp(target_ptr, "NONE", 4) == 0)
        {
            /* AI temporarily does not see the target. Keep the last
             * confirmed target for TARGET_LOST_TIMEOUT_MS so a single
             * missed frame cannot make the robot start searching. */
            target_visible_now = 0U;
        }
    }

    if (command_ptr == NULL)
    {
        robot_command = ROBOT_STOP;
        return;
    }

    command_ptr += 8;

    if (strncmp(command_ptr, "FORWARD", 7) == 0)
    {
        robot_command = ROBOT_FORWARD;
        esp32_command_received = 1U;
    }
    else if (strncmp(command_ptr, "BACKWARD", 8) == 0)
    {
        robot_command = ROBOT_BACKWARD;
        esp32_command_received = 1U;
    }
    else if (strncmp(command_ptr, "LEFT", 4) == 0)
    {
        robot_command = ROBOT_LEFT;
        esp32_command_received = 1U;
    }
    else if (strncmp(command_ptr, "RIGHT", 5) == 0)
    {
        robot_command = ROBOT_RIGHT;
        esp32_command_received = 1U;
    }
    else if (strncmp(command_ptr, "STOP", 4) == 0)
    {
        robot_command = ROBOT_STOP;
        esp32_command_received = 1U;
    }
    else
    {
        robot_command = ROBOT_STOP;
    }
}

void ESP32_Send_ACK(uint32_t sequence)
{
    char tx_buffer[48];
    int length;

    length = sprintf(tx_buffer, "ACK:STM32;SEQ:%lu\r\n", (unsigned long)sequence);

    HAL_UART_Transmit(&huart3, (uint8_t *)tx_buffer, (uint16_t)length, 100);
}

void ESP32_Send_Event(const char *event_name)
{
    char tx_buffer[64];
    int length;

    if (event_name == NULL)
        return;

    length = sprintf(tx_buffer, "EVENT:%s\r\n", event_name);
    HAL_UART_Transmit(&huart3, (uint8_t *)tx_buffer, (uint16_t)length, 100);
}

void ESP32_Send_Telemetry(void)
{
    char tx_buffer[160];
    int length;

    length = sprintf(tx_buffer,
                     "HC:F=%.1f;L=%.1f;R=%.1f;SPD=%ld,%ld,%ld,%ld\r\n",
                     distance_front, distance_left, distance_right,
                     (long)speed_FL, (long)speed_FR,
                     (long)speed_RL, (long)speed_RR);

    HAL_UART_Transmit(&huart3, (uint8_t *)tx_buffer, (uint16_t)length, 100);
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

#ifdef  USE_FULL_ASSERT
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
