/**************************************************************
* Class::  CSC-615-01 Fall 2025
* Name:: Carlos Michael Rodriguez-Malak
* Student ID:: 923786536
* Github-Name:: codeMalak
* Project:: RC Project
*
* File:: encoder.h
*
* Description:: 
*
*
**************************************************************/


#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>
#include <pigpio.h>
#include <stdio.h>
#include <limits.h>

int Encoder_Init();
void gpioAlert(int gpio, int level, uint32_t tick);
int32_t Encoder_ReadCount_0();
int32_t Encoder_ReadCount_1();
double Encoder_GetRPM_0();
double Encoder_GetRPM_1();
void Encoder_Update();
void Encoder_Close();


#endif
