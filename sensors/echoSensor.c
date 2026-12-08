/**************************************************************
 * Class::  CSC-615-01 Fall 2025
 * Name:: Carlos Michael Rodriguez-Malak
 * Student ID:: 923786536
 * Github-Name:: codeMalak
 * Project:: Assignment 2 - Tapeless Measure
 *
 * File:: assignment2.c
 *
 * Description:: Using an echo sensor to calculate distance in centimenters and
 *inches. Simulates a tapemeasure to determine distance from betweem 2
 *centimeters up to 4 meters.
 *
 **************************************************************/

#include "echoSensor.h"

double ObjectDetect() {

  int PIN_TRIGGER = 4;
  int PIN_ECHO = 17;

  if (gpioInitialise() < 0) {
    printf("pigpio initialisation failed.");
    return 1;
  } else {

    printf("pigpio initialised okay.");

    gpioSetMode(PIN_TRIGGER, PI_OUTPUT);
    gpioSetMode(PIN_ECHO, PI_INPUT);

    // Set trigger to low
    gpioWrite(PIN_TRIGGER, PI_OFF);

    // Send a 10 micro second pulse
    gpioWrite(PIN_TRIGGER, PI_ON);
    gpioDelay(10);
    gpioWrite(PIN_TRIGGER, PI_OFF);

    // this waits for echo to go to high
    printf("gpioREad for ECHO is: %d", gpioRead(PIN_ECHO));
    while (gpioRead(PIN_ECHO) == 0)
      ;
    uint32_t start = gpioTick();

    // Wait for echo to go LOW
    printf("gpioRead for ECHO is: %d", gpioRead(PIN_ECHO));
    while (gpioRead(PIN_ECHO) == 1)
      ;
    uint32_t end = gpioTick();

    // Calculate duration microseconds
    uint32_t pulseDuration = end - start;

    double distCentimeters = (pulseDuration / 2.0) * 0.034029;
    double distInches = ((pulseDuration / 2.0) * 0.034029) / 2.54;

    printf("Distance: %.2f cm | %.2f in\n", distCentimeters, distInches);
    return (distCentimeters);
  }

  return -1;
}
