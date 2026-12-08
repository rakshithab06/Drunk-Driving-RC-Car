/**************************************************************
* Class::  CSC-615-01 Fall 2025
* Name:: Carlos Michael Rodriguez-Malak, 
* Student ID:: 923786536
* Github-Name:: codeMalak
* Project:: 
*
* File:: followLine.c
*
* Description:: Using threads create a program that reads data from
*		the TCRT5000(Line Sensor).
*
*
**************************************************************/

#include <pigpio.h>
#include <stdio.h>
#include <pthread.h>
#include <signal.h>
#include <stdlib.h>

#define LINESENSOR1	17
#define LINESENSOR2	27
#define LINESENSOR3	22

#define DELAYPERREAD	500000 // .5 seconds

void *ReadDetectionSensor(void *);
void *ReadLineSensor1(void *);
void *ReadLineSensor2(void *);
void *ReadLineSensor3(void *);
void SignalHandler(int sig);

struct {
    int sensorPin;
    int sensorData;
} sensorParams;


int main(int args, char* argc[]){
    if(gpioInitialise() < 0)
    {
        printf("Failed to init GPIO");
        return -1;
    }

    // used to capture singals
    signal(SIGINT, SignalHandler);

    // Thread creation
    pthread_t thread1;	// line sensor 1 thread
    pthread_t thread2;	// line sensor 2 thread
    pthread_t thread3;	// line sensor 3 thread

    // track sensors data
    volatile int detectionSensor = 1;
    volatile int lineSensor1 = 1;
    volatile int lineSensor2 = 1;
    volatile int lineSensor3 = 1;

    while(1)
    {
        if(pthread_create(&thread1, NULL, ReadLineSensor1, (void*)&lineSensor1) != 0)
        {
	    printf("thread 1 failed\n");
        }

	if(pthread_create(&thread2, NULL, ReadLineSensor2, (void*)&lineSensor2) != 0)
        {
            printf("thread 2 failed\n");
        }

	if(pthread_create(&thread3, NULL, ReadLineSensor3, (void*)&lineSensor3) != 0)
        {
            printf("thread 3 failed\n");
        }

	pthread_join(thread1, NULL);
	pthread_join(thread2, NULL);
	pthread_join(thread3, NULL);

	if(lineSensor1 == 0)
	{
	    printf("Off The Line! - Line Sensor 1 from GPIO pin %d: %d\n",LINESENSOR1, lineSensor1);
	}
	else
	{
	    printf("On The Line! - Line Sensor 1 from GPIO pin %d: %d\n",LINESENSOR1, lineSensor1);
	}
	
	if(lineSensor2 == 0)
        {
            printf("Off The Line! - Line Sensor 2 from GPIO pin %d: %d\n",LINESENSOR2, lineSensor2);
        }
        else
        {
            printf("On The Line! - Line Sensor 2 from GPIO pin %d: %d\n",LINESENSOR2, lineSensor2);
        }

	if(lineSensor3 == 0)
        {
            printf("Off The Line! - Line Sensor 3 from GPIO pin %d: %d\n",LINESENSOR3, lineSensor3);
        }
        else
        {
            printf("On The Line! - Line Sensor 3 from GPIO pin %d: %d\n",LINESENSOR3, lineSensor3);
        }

    }
    gpioTerminate();

    return 0;
}

/*
* Read Data from the Line sensor to update our variable while using threads
  *** Can implement a struct instead of 3 seperate functions ***
*/
void * ReadLineSensor1(void * sensorData)
{
    gpioSetMode(LINESENSOR1, PI_INPUT);
    *(int*)sensorData = gpioRead(LINESENSOR1);
    //printf("Reading Line Sensor GPIO pin %d: %d\n",LINESENSOR, *(int*)sensorData);
    gpioDelay(DELAYPERREAD);

    return NULL;
}

void * ReadLineSensor2(void * sensorData)
{
    gpioSetMode(LINESENSOR2, PI_INPUT);
    *(int*)sensorData = gpioRead(LINESENSOR2);
    //printf("Reading Line Sensor GPIO pin %d: %d\n",LINESENSOR, *(int*)sensorData);
    gpioDelay(DELAYPERREAD);

    return NULL;
}


void * ReadLineSensor3(void * sensorData)
{
    gpioSetMode(LINESENSOR3, PI_INPUT);
    *(int*)sensorData = gpioRead(LINESENSOR3);
    //printf("Reading Line Sensor GPIO pin %d: %d\n",LINESENSOR, *(int*)sensorData);
    gpioDelay(DELAYPERREAD);

    return NULL;
}
/*
* Catch all of our signals here
*/
void SignalHandler(int sig)
{
    if(sig == 2) // used to catch crtl+c
    {
	printf("\nctrl + c caught\n");
	gpioTerminate();
	exit(sig);
    }
    // all other signals
    printf("\nSingal caught: %d\n", sig);
    gpioTerminate();
    exit(sig);
}
