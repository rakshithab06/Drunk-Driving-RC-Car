// i2c.h
#ifndef I2C_H
#define I2C_H

#include <stdint.h>
#include <stddef.h>

// Define I2C device structure
typedef struct {
    int fd;          // File descriptor for /dev/i2c-X
    uint8_t addr;    // I2C device address
} I2CDevice;

// Function prototypes
int I2C_begin(I2CDevice* dev, const char* bus, uint8_t addr);
void I2C_writeByte(I2CDevice* dev, uint8_t reg, uint8_t value);
void I2C_writeBytes(I2CDevice* dev, uint8_t reg, uint8_t* data, size_t len);
void I2C_close(I2CDevice* dev);
int I2C_setSlaveAddress(I2CDevice* dev, uint8_t addr);
uint8_t I2C_readByte(I2CDevice* dev, uint8_t reg);
#endif

