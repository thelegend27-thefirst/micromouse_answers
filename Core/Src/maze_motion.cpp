#include "maze_motion.hpp"
#include "maze_config.hpp"
#include "motor_driver.h"

#if MAZE_ENABLE_MOTION
#include "bno055.hpp"
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include "tim.h"

extern QueueHandle_t imuQueue;

#if MAZE_ENCODER_TICKS_PER_CELL == 0
#error Set MAZE_ENCODER_TICKS_PER_CELL from measured wheel encoder counts.
#endif

// This layer is intentionally simple: fixed PWM, encoder stopping, gyro turn
// stopping, and hard timeouts. Upgrade to closed-loop wheel/heading control
// for high-speed running; do not assume these values are calibrated.

static bool readYaw(float& yaw, uint32_t& sampleTicks)
{
    IMU_readings imu{};
    if (xQueuePeek(imuQueue, &imu, 0) != pdTRUE)
        return false;

    if ((xTaskGetTickCount() - imu.timestamp_ticks) > pdMS_TO_TICKS(100))
        return false;

    if (imu.calib_gyro < 2)
        return false;

    yaw = imu.yaw_deg;
    sampleTicks = imu.timestamp_ticks;
    return true;
}

static float signedAngleChange(float current, float previous)
{
    float change = current - previous;
    while (change > 180.0f) change -= 360.0f;
    while (change < -180.0f) change += 360.0f;
    return change;
}

static uint32_t encoderStep(uint16_t current, uint16_t previous)
{
    // Count wrap is fine if fewer than 32768 counts arrive per poll.
    const int16_t delta = static_cast<int16_t>(
        static_cast<uint16_t>(current - previous));
    return static_cast<uint32_t>(delta < 0 ? -static_cast<int32_t>(delta) : delta);
}
#endif

bool MazeMotion_Init()
{
    motor_init();
    motor_brake();
#if MAZE_ENABLE_MOTION
    if (HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL) != HAL_OK)
        return false;
    if (HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL) != HAL_OK)
        return false;
#endif
    return true;
}

bool MazeMotion_Turn(MazeDirection current, MazeDirection target)
{
    if (current == target)
        return true;

#if !MAZE_ENABLE_MOTION
    motor_brake();
    return false;
#else
    const uint8_t difference = (
        static_cast<uint8_t>(target) + 4u - static_cast<uint8_t>(current)) & 0x03u;
    const float targetAngle = difference == 2u ? 180.0f : 90.0f;

    float previousYaw = 0.0f;
    uint32_t previousSample = 0;
    if (!readYaw(previousYaw, previousSample))
        return false;

    if (difference == 3u)
        motor_left(MAZE_TURN_PWM);
    else
        motor_right(MAZE_TURN_PWM);

    float accumulatedAngle = 0.0f;
    const TickType_t started = xTaskGetTickCount();
    bool success = false;
    while ((xTaskGetTickCount() - started) < pdMS_TO_TICKS(MAZE_TURN_TIMEOUT_MS))
    {
        float yaw = 0.0f;
        uint32_t sample = 0;
        if (readYaw(yaw, sample) && sample != previousSample)
        {
            accumulatedAngle += signedAngleChange(yaw, previousYaw);
            previousYaw = yaw;
            previousSample = sample;

            if (accumulatedAngle >= targetAngle - 3.0f ||
                accumulatedAngle <= -(targetAngle - 3.0f))
            {
                success = true;
                break;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }

    motor_brake();
    vTaskDelay(pdMS_TO_TICKS(50));
    return success;
#endif
}

bool MazeMotion_ForwardCell()
{
#if !MAZE_ENABLE_MOTION
    motor_brake();
    return false;
#else
    uint16_t previousLeft = static_cast<uint16_t>(TIM3->CNT);
    uint16_t previousRight = static_cast<uint16_t>(TIM4->CNT);
    uint32_t leftCount = 0;
    uint32_t rightCount = 0;

    motor_forward(MAZE_FORWARD_PWM);
    const TickType_t started = xTaskGetTickCount();
    bool success = false;
    while ((xTaskGetTickCount() - started) < pdMS_TO_TICKS(MAZE_FORWARD_TIMEOUT_MS))
    {
        const uint16_t left = static_cast<uint16_t>(TIM3->CNT);
        const uint16_t right = static_cast<uint16_t>(TIM4->CNT);
        leftCount += encoderStep(left, previousLeft);
        rightCount += encoderStep(right, previousRight);
        previousLeft = left;
        previousRight = right;

        if (leftCount >= MAZE_ENCODER_TICKS_PER_CELL &&
            rightCount >= MAZE_ENCODER_TICKS_PER_CELL)
        {
            success = true;
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }

    motor_brake();
    vTaskDelay(pdMS_TO_TICKS(50));
    return success;
#endif
}
