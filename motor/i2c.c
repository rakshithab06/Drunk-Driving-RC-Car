// i2c.c
#include "i2c.h"
#include <stdio.h>
#include <stdlib.h>
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <unistd.h>

int I2C_begin(I2CDevice* dev, const char* bus, uint8_t addr) {
    // Open I2C bus
    dev->fd = open(bus, O_RDWR);
    if (dev->fd < 0) {
        perror("Failed to open I2C device");
        return -1;
    }

    // Set slave address
    if (ioctl(dev->fd, I2C_SLAVE, addr) < 0) {
        perror("Failed to access I2C slave address");
        close(dev->fd);
        return -1;
    }

    dev->addr = addr;
    printf("I2C connected to address 0x%02X on %s\n", addr, bus);
    return 0;
}

uint8_t I2C_readByte(I2CDevice* dev, uint8_t reg) {
    uint8_t value;
    if (write(dev->fd, &reg, 1) != 1) {
        perror("I2C write (for read) failed");
        return 0;
    }
    if (read(dev->fd, &value, 1) != 1) {
        perror("I2C read failed");
        return 0;
    }
    return value;
}


int I2C_setSlaveAddress(I2CDevice* dev, uint8_t addr) {
    if (ioctl(dev->fd, I2C_SLAVE, addr) < 0) {
        perror("Failed to set I2C slave address");
        return -1;
    }
    return 0;
}

void I2C_writeByte(I2CDevice* dev, uint8_t reg, uint8_t value) {
    uint8_t buf[2] = { reg, value };
    if (write(dev->fd, buf, 2) != 2)
        perror("I2C writeByte failed");
}

void I2C_writeBytes(I2CDevice* dev, uint8_t reg, uint8_t* data, size_t len) {
    uint8_t buf[len + 1];
    buf[0] = reg;
    for (size_t i = 0; i < len; i++)
        buf[i + 1] = data[i];

    if (write(dev->fd, buf, len + 1) != (ssize_t)(len + 1))
        perror("I2C writeBytes failed");
}

void I2C_close(I2CDevice* dev) {
    if (dev->fd >= 0)
        close(dev->fd);
}

