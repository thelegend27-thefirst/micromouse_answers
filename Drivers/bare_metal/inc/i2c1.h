#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "stm32f411xe.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
@brief Initializes I2C1 at 100 kHz on PB8 (SCL) and PB9 (SDA)
@param none
@return none
*/
void I2C1_Init(void);

/*
@brief Writes bytes to an I2C peripheral
@param address 7-bit device address (BNO055 = 0x28 or 0x29)
@param data Pointer to bytes to send
@param length Number of bytes to send
@return true if successful, false otherwise
*/
bool I2C1_Write(uint8_t address, const uint8_t *data, uint16_t length);

/*
@brief Reads bytes from an I2C peripheral
@param address 7-bit device address
@param data Buffer to receive bytes
@param length Number of bytes to read
@return true if successful, false otherwise
*/
bool I2C1_Read(uint8_t address, uint8_t *data, uint16_t length);


//These ones are for the IMU I believe because it needs to write read without stop condition or something
/*
@brief Reads bytes beginning at a peripheral register
@param address 7-bit device address
@param reg Register address to read from
@param data Buffer to receive bytes
@param length Number of bytes to read
@return true if successful, false otherwise
*/
bool I2C1_ReadRegister(uint8_t address, uint8_t reg, uint8_t *data, uint16_t length);

/*
@brief Writes one byte to a peripheral register
@param address 7-bit device address
@param reg Register address to write to
@param value Byte to write
@return true if successful, false otherwise
*/
bool I2C1_WriteRegister(uint8_t address, uint8_t reg, uint8_t value);

#ifdef __cplusplus
}
#endif
