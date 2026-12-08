#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <time.h>

#include "LineSensor.h"
#include "DEV_Config.h" /* exposes DEV_ModuleInit/Exit and DEV_Digital_Read */

/* Simple test: initialize DEV layer, set internal pull-ups (bcm2835),
 * start line sensor thread, poll snapshot and print for 10 seconds.
 */

int main(void)
{
    /* init low-level device layer (bcm2835 init + i2c/gpio config) */
    if (DEV_ModuleInit() != 0)
    {
        fprintf(stderr, "DEV_ModuleInit failed\n");
        return 1;
    }

    if (LineSensor_Init() != 0)
    {
        fprintf(stderr, "LineSensor_Init failed\n");
        DEV_ModuleExit();
        return 1;
    }

    LineSensor_SetSampleRateHz(50.0f); /* 50 Hz sampling */
    LineSensor_SetPins(23, 24, 25);    /* BCM pins used by default */

    if (LineSensor_Start() != 0)
    {
        fprintf(stderr, "LineSensor_Start failed\n");
        LineSensor_Shutdown();
        DEV_ModuleExit();
        return 1;
    }

    /* run for 10 seconds, printing every 100 ms */
    for (int i = 0; i < 100; ++i)
    {
        LineSensorSnapshot snap;
        if (LineSensor_GetLatest(&snap))
        {
            printf("%02d:%02d:%02d  S0=%d S1=%d S2=%d\n",
                   (int)snap.ts.tv_sec % 60,
                   (int)(snap.ts.tv_nsec / 1000000) / 1000,
                   0,
                   snap.states[0], snap.states[1], snap.states[2]);
        }
        else
        {
            printf("No snapshot yet\n");
        }
        usleep(100000);
    }

    LineSensor_Stop();
    LineSensor_Shutdown();
    DEV_ModuleExit();
    return 0;
}