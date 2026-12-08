// motor_hat.h
#ifndef MOTOR_HAT_H
#define MOTOR_HAT_H

#include <stdint.h>
#include <stdio.h>
#include "i2c.h"

typedef uint8_t  UBYTE;
typedef uint16_t UWORD;

// Debug helper
#define DEBUG(fmt, ...) printf(fmt, ##__VA_ARGS__)

// Motor commands
#define FORWARD  1
#define BACKWARD 2
#define RELEASE  3

/* ---------------- MOTOR PINS ------------------- */
#define PWMB   5
#define BIN1   3
#define BIN2   4

#define AIN1   1
#define AIN2   2
#define PWMA   0

// Function prototypes
void Motor_Init(I2CDevice* dev, UWORD addr);
void Motor_Forward_A(I2CDevice *dev, int speed);
void Motor_Forward_B(I2CDevice *dev, int speed);
void Motor_Backward_A(I2CDevice *dev, int speed);
void Motor_Backward_B(I2CDevice *dev, int speed);
void Motor_Stop_A(I2CDevice *dev);
void Motor_Stop_B(I2CDevice *dev);
void Motor_Set_Speed_Forward_A(I2CDevice* dev, uint8_t speed);
void Motor_Set_Speed_Forward_B(I2CDevice* dev, uint8_t speed);

void Motor_SetPWM(I2CDevice* dev, uint8_t channel, uint16_t on, uint16_t off);
void Motor_Run(I2CDevice* dev, uint8_t motor, uint8_t command);
//void Motor_Stop(I2CDevice* dev, uint8_t motor);
void Motor_WriteByte(I2CDevice* dev, UBYTE reg, UBYTE value);
UBYTE Motor_ReadByte(I2CDevice* dev, UBYTE reg);
void Motor_SetLevel(I2CDevice* dev, UBYTE channel, UBYTE value);
void Motor_SetPWMFreq(I2CDevice* dev, UWORD freq);
void Motor_SetPwmDutyCycle(I2CDevice* dev, UBYTE channel, UWORD pulse);
void Set_Motor_Dir_Forward(I2CDevice* dev);

#endif

