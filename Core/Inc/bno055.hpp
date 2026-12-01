#pragma once

#include <stdint.h>

// All units are SI or degrees, not raw BNO055 register values.
struct IMU_readings
{
    float accel_x_mps2;
    float accel_y_mps2;
    float accel_z_mps2;

    float gyro_x_dps;
    float gyro_y_dps;
    float gyro_z_dps;

    float yaw_deg;
    float roll_deg;
    float pitch_deg;

    uint8_t calib_system;
    uint8_t calib_gyro;
    uint8_t calib_accel;
    uint8_t calib_mag;

    uint32_t timestamp_ticks;
};

/*
@brief Detects BNO055 and configures IMU fusion mode
@param none
@return true if successful, false otherwise
*/
bool BNO055_Init(void);

/*
@brief Reads accelerometer, gyroscope, orientation, and calibration
@param readings Reference to the readings struct to fill
@return true if successful, false otherwise; outputs are unchanged on failure
*/
bool BNO055_Read(IMU_readings& readings);
