/**************************************************************
 *
 * Class:: CSC-615-01 Spring 2024
 * Name:: Rakshitha Babu, Carlos Michael Rodriguez-Malak, Kaitlyn Ashby, Jia Yang
 * Student ID:: 922684305, 923786536, 922684305, 920328744
 * Github-Name:: rakshithab06, kashby2004, codeMalak, theboredkb
 * Project:: Assignment 6 - Autonomous Car
 * File:: LineSensor.h
 *
 * Description: Uses the project's DEV_Config / bcm2835 layer 
 *  for GPIO access. Runs a single sampling thread that reads N 
 *  sensors. Publishes a small snapshot accessible by other 
 *  threads. Supports a fast callback invoked from the sampling 
 *  thread. Supports blocking waiters (wait until any sensor 
 *  becomes active).
 *
 *
 *
 **************************************************************/

#ifndef DRUNKDRIVING_LINESENSOR_H
#define DRUNKDRIVING_LINESENSOR_H

#include <stdbool.h>
#include <time.h>
#include <stdint.h>

// Default pins (BCM numbering via DEV_Config macros).

#define LINESENSOR_DEFAULT_PIN0 23
#define LINESENSOR_DEFAULT_PIN1 24
#define LINESENSOR_DEFAULT_PIN2 25

// Snapshot for the three sensors.
// states[i] == 0 or 1 as returned by DEV_Digital_Read (0 = asserted).
typedef struct
{
    int states[3];
    struct timespec ts; // time when sample taken (CLOCK_REALTIME)
} LineSensorSnapshot;

/* Callback prototype for notifications.
 * Called from the sampling thread when a new sample is available.
 * Must be fast & non-blocking.
 */
typedef void (*LineSensor_Callback)(const LineSensorSnapshot *snap, void *userdata);

// Module lifecycle 
int LineSensor_Init(void);
void LineSensor_Shutdown(void);
int LineSensor_Start(void); // start sampling thread 
int LineSensor_Stop(void);  // stop thread and join 

// Query 
bool LineSensor_GetLatest(LineSensorSnapshot *out_snap);

// Wait/notify
bool LineSensor_WaitForAnyActive(unsigned int timeout_ms, LineSensorSnapshot *out_snap);

// Callback registration
void LineSensor_RegisterCallback(LineSensor_Callback cb, void *userdata);

// Configuration: set sample/poll rate (Hz) and pins before Start()
void LineSensor_SetSampleRateHz(float hz);
void LineSensor_SetPins(int pin0, int pin1, int pin2);

#endif //DRUNKDRIVING_LINESENSOR_H