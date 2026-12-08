// motor_hat.c
#include "motor_hat.h"
#include "i2c.h"
#include <unistd.h>
#include <math.h>
#include <stdio.h>

// PCA9685 registers
#define PCA9685_MODE1      0x00
#define PCA9685_PRESCALE   0xFE
#define LED0_ON_L          0x06
#define LED0_ON_H          0x07
#define LED0_OFF_L         0x08
#define LED0_OFF_H         0x09


void Motor_WriteByte(I2CDevice* dev, UBYTE reg, UBYTE value)
{
    I2C_writeByte(dev, reg, value);
}

UBYTE Motor_ReadByte(I2CDevice* dev, UBYTE reg)
{
    return I2C_readByte(dev, reg);
}

// BECAREFUL LEFT AND RIGHT WHEEL MATTER FOR FORWARD AND BACKWARDS
void Motor_Forward_A(I2CDevice *dev, int speed)
{
    Motor_SetLevel(dev, AIN1, 1);
    Motor_SetLevel(dev, AIN2, 0);
    Motor_SetPWM(dev, PWMA, 0, speed);
}

void Motor_Forward_B(I2CDevice *dev, int speed)
{
    Motor_SetLevel(dev, BIN1, 0);
    Motor_SetLevel(dev, BIN2, 1);
    Motor_SetPWM(dev, PWMB, 0, speed);
}

void Motor_Backward_A(I2CDevice *dev, int speed)
{
    Motor_SetLevel(dev, AIN1, 0);
    Motor_SetLevel(dev, AIN2, 1);
    Motor_SetPWM(dev, PWMA, 0, speed);
}

void Motor_Backward_B(I2CDevice *dev, int speed)
{
    Motor_SetLevel(dev, BIN1, 1);
    Motor_SetLevel(dev, BIN2, 0);
    Motor_SetPWM(dev, PWMB, 0, speed);
}

void Motor_Stop_A(I2CDevice *dev)
{
    Motor_SetPWM(dev, PWMA, 0, 100);
    Motor_SetLevel(dev, AIN1, 0);
    Motor_SetLevel(dev, AIN2, 0);

}

void Motor_Stop_B(I2CDevice *dev)
{
    Motor_SetPWM(dev, PWMB, 0, 100);
    Motor_SetLevel(dev, BIN1, 0);
    Motor_SetLevel(dev, BIN2, 0);
}

void Motor_SetPWMFreq(I2CDevice* dev, UWORD freq)
{
    float prescaleval = 25000000.0;
    prescaleval /= 4096.0;
    prescaleval /= freq;
    prescaleval -= 1.0;
    uint8_t prescale = (uint8_t)floor(prescaleval + 0.5);

    uint8_t oldmode = Motor_ReadByte(dev, PCA9685_MODE1);
    uint8_t newmode = (oldmode & 0x7F) | 0x10; // sleep
    Motor_WriteByte(dev, PCA9685_MODE1, newmode);
    Motor_WriteByte(dev, PCA9685_PRESCALE, prescale);
    Motor_WriteByte(dev, PCA9685_MODE1, oldmode);
    usleep(5000);
    Motor_WriteByte(dev, PCA9685_MODE1, oldmode | 0xA1);
}

void Motor_SetPWM(I2CDevice* dev, uint8_t channel, uint16_t on, uint16_t off)
{
    Motor_WriteByte(dev, LED0_ON_L + 4 * channel, on & 0xFF);
    Motor_WriteByte(dev, LED0_ON_H + 4 * channel, on >> 8);
    Motor_WriteByte(dev, LED0_OFF_L + 4 * channel, off & 0xFF);
    Motor_WriteByte(dev, LED0_OFF_H + 4 * channel, off >> 8);
}

void Motor_SetPwmDutyCycle(I2CDevice* dev, UBYTE channel, UWORD pulse)
{
    Motor_SetPWM(dev, channel, 0, pulse * (4096 / 100) - 1);
}

void Motor_SetLevel(I2CDevice* dev, UBYTE channel, UBYTE value)
{
    if (value == 1)
        Motor_SetPWM(dev, channel, 0, 4095);
    else
        Motor_SetPWM(dev, channel, 0, 0);
}

void Motor_Init(I2CDevice* dev, UWORD addr)
{
    I2C_begin(dev, "/dev/i2c-1", addr);
    I2C_setSlaveAddress(dev, addr);
    Motor_WriteByte(dev, PCA9685_MODE1, 0x00); // normal mode
}

void Motor_Set_Speed_Forward_A(I2CDevice* dev, uint8_t speed)
{
    Motor_SetPWM(dev, PWMA, 0, speed);
}

void Motor_Set_Speed_Forward_B(I2CDevice* dev, uint8_t speed)
{
    Motor_SetPWM(dev, PWMB, 0, speed);
}

void Set_Motor_Dir_Forward(I2CDevice* dev)
{
    DEBUG("Forward\r\n");
    Motor_SetLevel(dev, BIN1, 0);
    Motor_SetLevel(dev, BIN2, 1);
}
