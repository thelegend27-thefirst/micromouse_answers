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
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "stm32f4xx_hal_i2c.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "adc.h"
#include "dma.h"
#include "gpio.h"
#include "i2c.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "system_clock.h"
#include "gpio.hpp"
#include "motor_driver.h"
#include "i2c1.h" 
#include "adc1.h"
#include "IR_sensors.hpp"
#include "bno055.hpp"
#include "maze.hpp"
#include "maze_config.hpp"
#include "maze_motion.hpp"
 
void StartDefaultTask(void *argument);
void IR_sensor_task(void *argument);
void BLE_telemetry_task(void *arguement);
void IMU_task(void *arguement);

struct IR_readings{
    uint16_t right_IR_sensor;
    uint16_t left_IR_sensor;
    uint16_t front_left_IR_sensor;
    uint16_t front_right_IR_sensor;
};

QueueHandle_t irQueue;
QueueHandle_t imuQueue;

// Optional debugger counters (do not mean that the whole firmware has failed).
volatile uint32_t imuReadErrors = 0;
volatile uint32_t imuInitErrors = 0;

// Inspect these in your debugger while testing the maze planner.
// Status: 0=starting, 1=needs IR calibration, 2=waiting for IR,
// 3=planning-only, 4=moving, 5=goal, 6=no route, 7=motion error.
volatile uint8_t mazeStatus = 0;
volatile uint8_t mazeX = 0;
volatile uint8_t mazeY = 0;
volatile uint8_t mazeHeading = 0;
volatile uint8_t mazePlannedDirection = 0;
volatile uint16_t mazeDistance = 0;

// The large 16x16 map and BFS queue live in static RAM, NOT the RTOS task stack.
static Maze maze;

int main(void)
{
  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* Configure the system clock */
  SystemClock_Config();

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART2_UART_Init();
  MX_USART1_UART_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_SPI2_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM11_Init();

  /* Create the thread(s) */
  /* creation of defaultTask */
  BaseType_t result = xTaskCreate(
    StartDefaultTask,
    "defaultTask",
    512,
    NULL,
    2,
    NULL
  );

  if (result != pdPASS) {
    Error_Handler();
  }

  BaseType_t result2 = xTaskCreate(
      IR_sensor_task,
      "IR_sensors",
      128,
      NULL,
      4,
      NULL
  );

  if (result2 != pdPASS) {
    Error_Handler();
  }

  BaseType_t result3 = xTaskCreate(
      BLE_telemetry_task,
      "Bluetooth telemetry",
      128,
      NULL,
      1,
      NULL
  );

  if (result3 != pdPASS) {
    Error_Handler();
  }

  BaseType_t result4 = xTaskCreate(
      IMU_task,
      "IMU",
      128,
      NULL,
      3,
      NULL
  );

  if (result4 != pdPASS) {
    Error_Handler();
  }

  irQueue = xQueueCreate(1, sizeof(IR_readings));
  imuQueue = xQueueCreate(1, sizeof(IMU_readings));

  if (irQueue == NULL || imuQueue == NULL)
        Error_Handler();

  /* Init scheduler */
  vTaskStartScheduler();

  /* We should never get here as control is now taken by the scheduler */
  Error_Handler();
  /* Infinite loop */
  while (1)
  {
    
  }
}


/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
        if (xQueuePeek(irQueue, &ir, pdMS_TO_TICKS(100)) != pdTRUE ||
            (xTaskGetTickCount() - ir.timestamp_ticks) > pdMS_TO_TICKS(50))
        {
            mazeStatus = 2;
            motor_brake();
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        const bool leftWall = ir.left_IR_sensor >= MAZE_IR_LEFT_THRESHOLD;
        const bool rightWall = ir.right_IR_sensor >= MAZE_IR_RIGHT_THRESHOLD;
        const bool frontWall =
            ir.front_left_IR_sensor >= MAZE_IR_FRONT_LEFT_THRESHOLD ||
            ir.front_right_IR_sensor >= MAZE_IR_FRONT_RIGHT_THRESHOLD;

        maze.observe(pose.x, pose.y, pose.heading, leftWall, frontWall, rightWall);
        maze.floodFill();
        mazeDistance = maze.distance(pose.x, pose.y);

        MazeDirection next = pose.heading;
        if (!maze.chooseNext(pose, next))
        {
            mazeStatus = 6;
            break;
        }
        mazePlannedDirection = static_cast<uint8_t>(next);

#if MAZE_ENABLE_MOTION
        mazeStatus = 4;
        if (!MazeMotion_Turn(pose.heading, next))
        {
            mazeStatus = 7;
            break;
        }
        pose.heading = next;

        // Advance the software position only after both wheel encoders confirm
        // that the mouse physically traveled one cell.
        if (!MazeMotion_ForwardCell())
        {
            mazeStatus = 7;
            break;
        }
        uint8_t nextX = 0, nextY = 0;
        if (!maze.neighbor(pose.x, pose.y, next, nextX, nextY))
        {
            mazeStatus = 7;
            break;
        }
        pose.x = nextX;
        pose.y = nextY;
#else
        // Planner/test mode: inspect mazePlannedDirection in the debugger.
        // Do NOT update coordinates when the wheels have not moved.
        mazeStatus = 3;
        motor_brake();
        LED.toggle();
        vTaskDelay(pdMS_TO_TICKS(200));
#endif
    }

    motor_brake();
    while (1)
    {
        LED.toggle();
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

void IR_sensor_task(void *argument)
{
    GPIO IR_LED1(GPIOB, GPIO_PIN_2);
    GPIO IR_LED2(GPIOB, GPIO_PIN_4);
    GPIO IR_LED3(GPIOB, GPIO_PIN_5);
    GPIO IR_LED4(GPIOB, GPIO_PIN_12);

    ADC1_Init();
    Delay_US_Init();

    enum IR_Receiver
    {
        IR_OUT_1 = 10,
        IR_OUT_2 = 4,
        IR_OUT_3 = 6,
        IR_OUT_4 = 7
    };

    IR_readings readings{};
    TickType_t lastWakeTime = xTaskGetTickCount();

    while (1)
    {
        // These may be mismatched; check during testing.
        readings.right_IR_sensor = IR_Read(IR_LED1, IR_OUT_1);
        readings.left_IR_sensor = IR_Read(IR_LED2, IR_OUT_2);
        readings.front_right_IR_sensor = IR_Read(IR_LED3, IR_OUT_3);
        readings.front_left_IR_sensor = IR_Read(IR_LED4, IR_OUT_4);

        readings.timestamp_ticks = xTaskGetTickCount();
        xQueueOverwrite(irQueue, &readings);
        vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(10));
    }
}

void IR_sensor_task(void *argument)
{
  GPIO IR_LED1(GPIOB, GPIO_PIN_2);
  GPIO IR_LED2(GPIOB, GPIO_PIN_4);
  GPIO IR_LED3(GPIOB, GPIO_PIN_5);
  GPIO IR_LED4(GPIOB, GPIO_PIN_12);

  ADC1_Init();
  Delay_US_Init();

  enum IR_Receiver
  {
      IR_OUT_1 = 10,
      IR_OUT_2 = 4,
      IR_OUT_3 = 6,
      IR_OUT_4 = 7
  };

  IR_readings readings{};

  //what time is it right now
  TickType_t lastWakeTime = xTaskGetTickCount();

  /* Infinite loop */
  while(1)
  {
    //these may be mismatched, check during testing
    readings.right_IR_sensor = IR_Read(IR_LED1, IR_OUT_1);
    readings.left_IR_sensor = IR_Read(IR_LED2, IR_OUT_2);
    readings.front_right_IR_sensor = IR_Read(IR_LED3, IR_OUT_3);
    readings.front_left_IR_sensor = IR_Read(IR_LED4, IR_OUT_4);

    xQueueOverwrite(irQueue, &readings);
    
    //task sleeps until lastwaketime + 10 ticks
    vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(10));
  }
}

void BLE_telemetry_task(void *argument)
{
  /* USER CODE BEGIN 5 */
  
  /* Infinite loop */
  while(1)
  {
    vTaskDelay(10);
  }
  /* USER CODE END 5 */
}

void IMU_task(void *argument)
{
    // I2C1_Init() is called in main() before starting FreeRTOS.
    // BNO055_Init() uses task delays, so it belongs here.
    while (!BNO055_Init())
    {
        ++imuInitErrors;
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    IMU_readings readings{};
    uint8_t consecutiveErrors = 0;
    TickType_t lastWakeTime = xTaskGetTickCount();

    while (1)
    {
        if (BNO055_Read(readings))
        {
            readings.timestamp_ticks = xTaskGetTickCount();
            xQueueOverwrite(imuQueue, &readings);
            consecutiveErrors = 0;
        }
        else
        {
            ++imuReadErrors;
            ++consecutiveErrors;

            // If disconnected or reset, try to initialize again.
            if (consecutiveErrors >= 10)
            {
                while (!BNO055_Init())
                {
                    ++imuInitErrors;
                    vTaskDelay(pdMS_TO_TICKS(1000));
                }
                consecutiveErrors = 0;
                lastWakeTime = xTaskGetTickCount();
            }
        }
        vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(10));
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM10)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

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
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
