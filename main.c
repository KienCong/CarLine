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
#include <stdbool.h>
#include <stdlib.h>
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* ================= DEFINE ================= */
// Motor L298N
#define IN1_PORT  GPIOC
#define IN1_PIN   GPIO_PIN_9
#define IN2_PORT  GPIOC
#define IN2_PIN   GPIO_PIN_10
#define IN3_PORT  GPIOC
#define IN3_PIN   GPIO_PIN_11
#define IN4_PORT  GPIOC
#define IN4_PIN   GPIO_PIN_12

// PWM
#define PWM_TIM         htim1
#define PWM_CH_RIGHT    TIM_CHANNEL_1
#define PWM_CH_LEFT     TIM_CHANNEL_2
// Sensor
#define SENSOR_PORT GPIOB
#define S1_PIN GPIO_PIN_0
#define S2_PIN GPIO_PIN_1
#define S3_PIN GPIO_PIN_2
#define S4_PIN GPIO_PIN_3
#define S5_PIN GPIO_PIN_4

#define SPEED_MAX   990
#define SPEED_MID   450
#define SPEED_BRAKE 150

#define LIMIT_TOP   999
#define LIMIT_BOT  -850


#define KI 0.0001f
#define KP 65.0f   // Tăng từ 55 lên 65 để bẻ lái dứt khoát hơn
#define KD 32.0f   // Tăng mạnh từ 18 lên 32 để triệt tiêu lực quán tính văng cua

// [TH�?M M�?I] Header và Footer cho gói tin UART
#define FRAME_HEADER 0xAA
#define FRAME_FOOTER 0xBB
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* ========================================================================= */
uint8_t raw_state = 0;

struct CarControl {
    float P, I, D;
    float PID_value;
    int errorNow;
    int errorPrev;
    bool lastDirection;
} car = {0};

volatile bool user_stop_flag = false; // Cờ dừng khẩn cấp
uint8_t rx_data;                      // Biến chứa 1 byte từ ESP32
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim1;

UART_HandleTypeDef huart6;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_USART6_UART_Init(void);
/* USER CODE BEGIN PFP */
// [TH�?M M�?I] Khai báo hàm gửi UART
void ESP32_Send_Action(uint8_t action);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/**
 * CHÂN IN1 V�?I PINC9
 * CHÂN IN2 V�?I PINC10
 * CHÂN IN3 V�?I PINC11
 * CHÂN IN4 V�?I PINC12
 */
void init_pwm() {
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
}
/* ========================================================================= */
/* ================= FUNCTION ================= */
int constrain(int x, int min, int max) {
    if (x < min) return min;
    if (x > max) return max;
    return x;
}

void go_custom(int speedL, int speedR) {
    // RIGHT
    if (speedR >= 0) {
        HAL_GPIO_WritePin(IN1_PORT, IN1_PIN, 1);
        HAL_GPIO_WritePin(IN2_PORT, IN2_PIN, 0);
        __HAL_TIM_SET_COMPARE(&PWM_TIM, PWM_CH_RIGHT, speedR);
    } else {
        HAL_GPIO_WritePin(IN1_PORT, IN1_PIN, 0);
        HAL_GPIO_WritePin(IN2_PORT, IN2_PIN, 1);
        __HAL_TIM_SET_COMPARE(&PWM_TIM, PWM_CH_RIGHT, -speedR);
    }

    // LEFT
    if (speedL >= 0) {
        HAL_GPIO_WritePin(IN3_PORT, IN3_PIN, 1);
        HAL_GPIO_WritePin(IN4_PORT, IN4_PIN, 0);
        __HAL_TIM_SET_COMPARE(&PWM_TIM, PWM_CH_LEFT, speedL);
    } else {
        HAL_GPIO_WritePin(IN3_PORT, IN3_PIN, 0);
        HAL_GPIO_WritePin(IN4_PORT, IN4_PIN, 1);
        __HAL_TIM_SET_COMPARE(&PWM_TIM, PWM_CH_LEFT, -speedL);
    }
}
void motor_control(void) {

	 if (user_stop_flag == true) {
	        go_custom(0, 0); // Phanh đứng bánh
	        return;          // Thoát hàm lập tức, khóa xe
	    }
	  // ===== ĐỌC SENSOR =====
	    raw_state = 0;
	    raw_state |= HAL_GPIO_ReadPin(SENSOR_PORT, S1_PIN) << 4;
	    raw_state |= HAL_GPIO_ReadPin(SENSOR_PORT, S2_PIN) << 3;
	    raw_state |= HAL_GPIO_ReadPin(SENSOR_PORT, S3_PIN) << 2;
	    raw_state |= HAL_GPIO_ReadPin(SENSOR_PORT, S4_PIN) << 1;
	    raw_state |= HAL_GPIO_ReadPin(SENSOR_PORT, S5_PIN) << 0;
	    if (raw_state == 0) {
	       int boost = 900;
	       int back  = -850;
	       car.I = 0;
	       if (car.lastDirection == 1) {
	              go_custom(back, boost);
	            }
	            else {
	                go_custom(boost, back);
	            }
	            return;
	        }

        switch (raw_state) {
     // ---- VẠCH B�?N PHẢI (Xe đang lệch Trái -> Cần rẽ PHẢI) ----
        case 16: car.errorNow = -8; car.lastDirection = 1; break;
        case 24: car.errorNow = -5; car.lastDirection = 1; break; // Tăng từ -4 lên -5
        case 8:  car.errorNow = -3; car.lastDirection = 1; break; // Tăng từ -2 lên -3
        case 12: car.errorNow = -1; car.lastDirection = 1; break;


    // ===== GIỮA =====
        case 4:  car.errorNow = 0; car.I = 0;
        break;
        case 14: car.errorNow = 0; car.I = 0;
        break;
    // ===== PHẢI =====
       case 6:  car.errorNow = 1;  car.lastDirection = 0; break;
       case 2:  car.errorNow = 3;  car.lastDirection = 0; break; // Tăng từ 2 lên 3
       case 3:  car.errorNow = 5;  car.lastDirection = 0; break; // Tăng từ 4 lên 5
       case 1:  car.errorNow = 8;  car.lastDirection = 0; break;

   // ---- GÓC VUÔNG B�?N PHẢI (Error Dương để rẽ Phải) ----
       case 7:
       case 15:

         car.errorNow = 8;
         car.lastDirection = 0;
         break;

  // ---- GÓC VUÔNG B�?N TR�?I (Error Âm để rẽ Trái) ----
       case 28:
       case 30:
         car.errorNow = -8;
         car.lastDirection = 1;
         break;

       case 31:
         car.errorNow = car.errorPrev;
         break;
         default: car.errorNow = car.errorPrev; break;
            }
        if (abs(car.errorNow) < 3)
            car.I += car.P;
        else
            car.I = 0;

        car.I = constrain(car.I, -200, 200);
        car.D = car.P - car.errorPrev;
        car.errorPrev = car.errorNow;
        car.PID_value = KP*car.P + KI*car.I + KD*car.D;
        // Dynamic Speed
        int base;
          base = SPEED_MAX - abs(car.errorNow) * 80;
          base = constrain(base, 550, SPEED_MAX);
        int sL = base + (int)car.PID_value;
        int sR = base - (int)car.PID_value;
        go_custom(constrain(sL, LIMIT_BOT, LIMIT_TOP),
                  constrain(sR, LIMIT_BOT, LIMIT_TOP));
}

void ESP32_Send_Action(uint8_t action) {
    // �?��? QUAN TRỌNG: Phải dùng từ khóa 'static' để mảng data không bị
    static uint8_t data[3];
    data[0] = FRAME_HEADER;
    data[1] = action;
    data[2] = FRAME_FOOTER;
    HAL_UART_Transmit_IT(&huart6, data, 3);
}
/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART6) {
        if (rx_data == '1') {
            user_stop_flag = true;  // Khóa xe
        }
        else if (rx_data == '0') {
            user_stop_flag = false; // Mở khóa xe
        }

        // Bật lại ngắt để chờ lệnh tiếp theo
        HAL_UART_Receive_IT(&huart6, &rx_data, 1);
    }
}
// [THÊM MỚI] Hàm tự động khôi phục UART khi bị nhiễu điện từ động cơ
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART6) {
        // 1. Xóa các cờ báo lỗi phần cứng (Overrun, Noise, Frame)
        __HAL_UART_CLEAR_OREFLAG(huart);
        __HAL_UART_CLEAR_NEFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);

        // 2. Kích hoạt lại ngắt nhận UART để xe không bị "điếc"
        HAL_UART_Receive_IT(&huart6, &rx_data, 1);
    }
}
/* USER CODE END 4 */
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
  MX_USART6_UART_Init();
  /* USER CODE BEGIN 2 */
  // CHÈN DÒNG NÀY VÀO �?ÂY: Ép cứng ngắt UART xuống mức 3, không cho nó đè PID
  HAL_NVIC_SetPriority(USART6_IRQn, 3, 0);
  // Khởi động phát PWM trên TIM1 cho ENA và ENB
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_UART_Receive_IT(&huart6, &rx_data, 1);
  uint32_t last_time = 0; // [THÊM MỚI] Các biến phục vụ thuật toán định thời gửi ESP32
  uint32_t last_straight_time = 0; // Đếm thời gian gửi đi thẳng định kỳ
  uint32_t turn_start_time = 0; // Đánh dấu mốc bắt đầu rẽ
  bool is_turning = false; // Cờ khóa (debounce) chống spam rẽ
  int current_action = 0; // 0: Thẳng, 1: Trái, 2: Phải
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */
      if (HAL_GetTick() - last_time >= 1)
      {
      last_time = HAL_GetTick();
      motor_control();
      }
      // =========================================================================
      // [THÊM MỚI] LOGIC GỬI ESP32 (GÓC CUA 1 LẦN - ĐI THẲNG ĐỊNH KỲ)
      // =========================================================================
      // Bước A: Xác định trạng thái xe hiện tại dựa vào raw_state (được cập nhật trong motor_control)
      if (raw_state == 28 || raw_state == 30) {
      current_action = 1; // Nhận diện ngã rẽ Trái
      } else if (raw_state == 7 || raw_state == 15) {
      current_action = 2; // Nhận diện ngã rẽ Phải
      } else {
      current_action = 0; // Đang đi thẳng hoặc bám line nhẹ
      }
      // Bước B1: Xử lý rẽ (Gửi sự kiện duy nhất 1 lần khi xe vừa bắt gặp góc vuông)
      if ((current_action == 1 || current_action == 2) && !is_turning) {
      ESP32_Send_Action((uint8_t)current_action);
      is_turning = true; // Bật cờ khóa, không cho gửi rẽ nữa
      turn_start_time = HAL_GetTick(); // Ghi nhớ mốc thời gian xe bắt đầu quay đầu
      }
      // Bước B2: Mở khóa trạng thái rẽ (Debounce)
      // Chờ ít nhất 600ms (thời gian ước lượng xe quay xong) VÀ cảm biến đã thấy line thẳng trở lại
      if (is_turning && (HAL_GetTick() - turn_start_time > 600) && (current_action == 0)) {
      is_turning = false; // Mở khóa, sẵn sàng bắt các ngã rẽ vuông góc tiếp theo
      }
      // Bước B3: Xử lý đi thẳng (Gửi định kỳ để đồ thị Python vẽ đoạn đường nét đứt)
      // Chỉ gửi khi xe KHÔNG nằm trong trạng thái rẽ
      if (current_action == 0 && !is_turning) {
      // Tần số khoảng 3.3Hz -> Cứ 300ms thì bắn 1 gói tin 00 lên ESP32
      if (HAL_GetTick() - last_straight_time >= 300) {
      ESP32_Send_Action(0);
      last_straight_time = HAL_GetTick(); // Reset bộ đếm
      }
      }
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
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
  htim1.Init.Prescaler = 15;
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
  * @brief USART6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART6_UART_Init(void)
{

  /* USER CODE BEGIN USART6_Init 0 */

  /* USER CODE END USART6_Init 0 */

  /* USER CODE BEGIN USART6_Init 1 */

  /* USER CODE END USART6_Init 1 */
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 9600;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART6_Init 2 */

  /* USER CODE END USART6_Init 2 */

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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4|GPIO_PIN_5, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_5|GPIO_PIN_9|GPIO_PIN_10|GPIO_PIN_11
                          |GPIO_PIN_12, GPIO_PIN_RESET);

  /*Configure GPIO pin : PA1 */
  GPIO_InitStruct.Pin = GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PA4 PA5 */
  GPIO_InitStruct.Pin = GPIO_PIN_4|GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PC5 PC9 PC10 PC11
                           PC12 */
  GPIO_InitStruct.Pin = GPIO_PIN_5|GPIO_PIN_9|GPIO_PIN_10|GPIO_PIN_11
                          |GPIO_PIN_12;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PB0 PB1 PB2 PB3
                           PB4 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_3
                          |GPIO_PIN_4;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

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
