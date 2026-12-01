#include "bno055.hpp"
#include "i2c1.h"
#include "FreeRTOS.h"
#include "task.h"

// BNO055 page 0 registers (BST-BNO055-DS000-18).
static constexpr uint8_t CHIP_ID_REG   = 0x00;
static constexpr uint8_t PAGE_ID_REG   = 0x07;
static constexpr uint8_t ACC_DATA_REG  = 0x08;
static constexpr uint8_t CALIB_STAT_REG = 0x35;
static constexpr uint8_t UNIT_SEL_REG  = 0x3B;
static constexpr uint8_t OPR_MODE_REG  = 0x3D;
static constexpr uint8_t PWR_MODE_REG  = 0x3E;

static constexpr uint8_t CHIP_ID_VALUE = 0xA0;
static constexpr uint8_t CONFIG_MODE   = 0x00;
static constexpr uint8_t IMU_MODE      = 0x08;

// BNO055 COM3 low = 0x28; COM3 high = 0x29.
static uint8_t bno055_address = 0x28;

// Read a signed 16-bit value stored least-significant byte first.
static int16_t BNO055_Signed16(const uint8_t* data)
{
    uint16_t raw = (uint16_t)data[0] | ((uint16_t)data[1] << 8);
    return (int16_t)raw;
}

bool BNO055_Init(void)
{
    uint8_t chip_id = 0;
    bool found = false;

    // Give the device time to boot, and handle either possible I2C address.
    for (uint8_t attempt = 0; attempt < 40 && !found; ++attempt)
    {
        const uint8_t addresses[2] = {0x28, 0x29};

        for (uint8_t i = 0; i < 2; ++i)
        {
            if (I2C1_ReadRegister(addresses[i], CHIP_ID_REG, &chip_id, 1) &&
                chip_id == CHIP_ID_VALUE)
            {
                bno055_address = addresses[i];
                found = true;
                break;
            }
        }

        if (!found)
            vTaskDelay(pdMS_TO_TICKS(50));
    }

    if (!found)
        return false;

    // Configuration registers are changed in CONFIG mode.
    if (!I2C1_WriteRegister(bno055_address, OPR_MODE_REG, CONFIG_MODE))
        return false;
    vTaskDelay(pdMS_TO_TICKS(25)); // Fusion mode -> config mode needs at least 19 ms.

    if (!I2C1_WriteRegister(bno055_address, PAGE_ID_REG, 0x00))
        return false;

    if (!I2C1_WriteRegister(bno055_address, PWR_MODE_REG, 0x00))
        return false; // Normal power mode.

    if (!I2C1_WriteRegister(bno055_address, UNIT_SEL_REG, 0x00))
        return false; // m/s^2, degrees/sec, degrees, Windows orientation format.

    if (!I2C1_WriteRegister(bno055_address, OPR_MODE_REG, IMU_MODE))
        return false;
    vTaskDelay(pdMS_TO_TICKS(20)); // Config mode -> fusion mode needs at least 7 ms.

    uint8_t mode = 0;
    return I2C1_ReadRegister(bno055_address, OPR_MODE_REG, &mode, 1) &&
           (mode & 0x0F) == IMU_MODE;
}

bool BNO055_Read(IMU_readings& readings)
{
    // The 24 bytes 0x08..0x1F contain accel XYZ, mag XYZ, gyro XYZ, and Euler H/R/P.
    // The magnetometer bytes are intentionally skipped in IMU fusion mode.
    uint8_t data[24] = {};
    uint8_t calib = 0;

    if (!I2C1_ReadRegister(bno055_address, ACC_DATA_REG, data, sizeof(data)))
        return false;

    if (!I2C1_ReadRegister(bno055_address, CALIB_STAT_REG, &calib, 1))
        return false;

    IMU_readings next = {};

    // Accelerometer: 100 LSB per m/s^2.
    next.accel_x_mps2 = BNO055_Signed16(&data[0]) / 100.0f;
    next.accel_y_mps2 = BNO055_Signed16(&data[2]) / 100.0f;
    next.accel_z_mps2 = BNO055_Signed16(&data[4]) / 100.0f;

    // Gyroscope starts at 0x14, which is byte 12 in our buffer.
    // Gyroscope: 16 LSB per degree/second.
    next.gyro_x_dps = BNO055_Signed16(&data[12]) / 16.0f;
    next.gyro_y_dps = BNO055_Signed16(&data[14]) / 16.0f;
    next.gyro_z_dps = BNO055_Signed16(&data[16]) / 16.0f;

    // Euler angles start at 0x1A, which is byte 18 in our buffer.
    // Euler angles: 16 LSB per degree.
    next.yaw_deg   = BNO055_Signed16(&data[18]) / 16.0f;
    next.roll_deg  = BNO055_Signed16(&data[20]) / 16.0f;
    next.pitch_deg = BNO055_Signed16(&data[22]) / 16.0f;

    next.calib_system = (calib >> 6) & 0x03;
    next.calib_gyro   = (calib >> 4) & 0x03;
    next.calib_accel  = (calib >> 2) & 0x03;
    next.calib_mag    = calib & 0x03;

    readings = next;
    return true;
}
