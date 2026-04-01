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
#include "i2c.h"
#include "i2s.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "usb_host.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
extern I2C_HandleTypeDef hi2c1;
extern I2S_HandleTypeDef hi2s3;
extern SPI_HandleTypeDef hspi1;
extern TIM_HandleTypeDef htim1;
extern UART_HandleTypeDef huart3;

uint8_t rx_data;
float dist_F, dist_R, dist_L;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void MX_USB_HOST_Process(void);

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#include <stdio.h>

// Redirects printf to the Bluetooth UART (USART3)
int __io_putchar(int ch) {
  HAL_UART_Transmit(&huart3, (uint8_t *)&ch, 1, 0xFFFF);
  return ch;
}

// Precision delay for the 10us trigger pulse
void delay_us(uint16_t us) {
    __HAL_TIM_SET_COUNTER(&htim1, 0);
    while (__HAL_TIM_GET_COUNTER(&htim1) < us);
}

// Function to calculate distance from an HC-SR04 sensor
float Get_distance(GPIO_TypeDef* Port, uint16_t TrigPin, uint16_t EchoPin) {
    // 1. Send 10us Trigger pulse
    HAL_GPIO_WritePin(Port, TrigPin, GPIO_PIN_SET);
    delay_us(10);
    HAL_GPIO_WritePin(Port, TrigPin, GPIO_PIN_RESET);

    // 2. Wait for Echo to start (with timeout)
    uint32_t timeout = 10000;
    while (!(HAL_GPIO_ReadPin(Port, EchoPin)) && timeout > 0) timeout--;

    // 3. Start timer and wait for Echo to end
    __HAL_TIM_SET_COUNTER(&htim1, 0);
    timeout = 10000;
    while (HAL_GPIO_ReadPin(Port, EchoPin) && timeout > 0) timeout--;

    // 4. Calculate: (Time * Speed of Sound) / 2
    uint32_t local_time = __HAL_TIM_GET_COUNTER(&htim1);
    return (local_time * 0.0343f) / 2.0f;
}

void Move_Forward(uint8_t state) {
    if(state == 1) {
        // Turn Motor A On
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_0, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_1, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_15, GPIO_PIN_SET); // Enable A

        // Turn Motor B On
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_2, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_3, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_SET); // Enable B
    } else {
        // Stop both motors
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_15, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_RESET);
    }
}

void Move_Left(uint8_t state) {
    if(state == 1) {
        // --- MOTOR A (Left Motor) - STAY STILL ---
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_0, GPIO_PIN_RESET); // IN1
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_1, GPIO_PIN_RESET); // IN2
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_15, GPIO_PIN_RESET); // DISABLE A (Blue LED stays OFF)

        // --- MOTOR B (Right Motor) - Spin FORWARD ---
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_2, GPIO_PIN_SET);   // IN3
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_3, GPIO_PIN_RESET); // IN4
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_SET);  // ENABLE B
    } else {
        // Stop both motors
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_15, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_RESET);
    }
}

void Move_Right(uint8_t state) {
    if(state == 1) {
        // --- MOTOR A (Left Motor) - Spin FORWARD ---
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_0, GPIO_PIN_SET);   // IN1
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_1, GPIO_PIN_RESET); // IN2
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_15, GPIO_PIN_SET);  // ENABLE A (Blue LED will light up!)

        // --- MOTOR B (Right Motor) - STAY STILL ---
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_2, GPIO_PIN_RESET); // IN3
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_3, GPIO_PIN_RESET); // IN4
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_RESET); // DISABLE B
    } else {
        // Stop both motors
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_15, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_RESET);
    }
}

void Move_Forward_Slow(uint16_t power_percent, uint16_t duration_ms) {
	 uint32_t startTime = HAL_GetTick();

	    // This loop runs for the total duration you want the turn to last
	    while ((HAL_GetTick() - startTime) < duration_ms) {
	        // 1. ON PHASE (Pulse Right)
	        Move_Forward(1);
	        HAL_Delay(power_percent);

	        // 2. OFF PHASE (Coast/Stop)
	        Move_Forward(0);
	        HAL_Delay(100 - power_percent);
	    }
}

void Move_Right_Slow(uint16_t power_percent, uint16_t duration_ms) {
    uint32_t startTime = HAL_GetTick();

    // This loop runs for the total duration you want the turn to last
    while ((HAL_GetTick() - startTime) < duration_ms) {
        // 1. ON PHASE (Pulse Right)
        Move_Right(1);
        HAL_Delay(power_percent);

        // 2. OFF PHASE (Coast/Stop)
        Move_Right(0);
        HAL_Delay(100 - power_percent);
    }
}

void Move_Left_Slow(uint16_t power_percent, uint16_t duration_ms) {
    uint32_t startTime = HAL_GetTick();

    // Run the pulsing loop until the total time (duration_ms) is up
    while ((HAL_GetTick() - startTime) < duration_ms) {
        // 1. ON PHASE (Perform the Left Turn)
        Move_Left(1);
        HAL_Delay(power_percent);

        // 2. OFF PHASE (Stop/Brake)
        Move_Left(0);
        HAL_Delay(100 - power_percent);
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
  MX_I2C1_Init();
  MX_I2S3_Init();
  MX_SPI1_Init();
  MX_TIM1_Init();
  MX_USART3_UART_Init();
  MX_USB_HOST_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_Base_Start(&htim1); // Start the microsecond timer
    printf("Robot Online! Bluetooth connected.\r\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
    while (1)
      {
    	//HAL_Delay(500);
            // 1. Read All Sensors
            dist_F = Get_distance(GPIOE, GPIO_PIN_9, GPIO_PIN_11);
            HAL_Delay(50);
            dist_R = Get_distance(GPIOE, GPIO_PIN_13, GPIO_PIN_15);
            HAL_Delay(50);
            dist_L = Get_distance(GPIOE, GPIO_PIN_5, GPIO_PIN_7);
            HAL_Delay(50);

            // Send Debug Info to Bluetooth
            printf("F:%.1f R:%.1f L:%.1f\r\n", dist_F, dist_R, dist_L);

            // 2. Right-Hand Rule Decision Tree
            if (dist_R > 20.0f) {
                // Priority 1: If there is an opening to the Right, turn Right
                printf("Action: Turn Right\r\n");
                Move_Right_Slow(50,175);
                HAL_Delay(800); // Time to complete a 90-degree turn
                Move_Forward_Slow(75,175);
                //HAL_Delay(500); // Move into the new path
            }
            else if (dist_F > 15.0f) {
                // Priority 2: If Right is blocked but Front is clear, go Straight
                printf("Action: Forward\r\n");
                Move_Forward_Slow(75,175);
            }
            else if (dist_L > 20.0f) {
                // Priority 3: If Right and Front are blocked, turn Left
                printf("Action: Turn Left\r\n");
                Move_Left_Slow(50,175);
                //HAL_Delay(800); // Time to complete a 90-degree turn
                Move_Forward_Slow(75,175);
            }
            else {
                // Priority 4: Dead End - Turn around (U-Turn)
                printf("Action: U-Turn\r\n");
                Move_Right_Slow(50,175);
                HAL_Delay(800); // Time to spin 180 degrees
            }

            // Heartbeat blink
            HAL_GPIO_TogglePin(GPIOD, GPIO_PIN_12);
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
