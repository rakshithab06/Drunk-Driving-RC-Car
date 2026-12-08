//
// Created by Kaitlyn Ashby on 12/2/25.
//
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <string.h>

#include "ColorSensor.h"

static void test_cb(const ColorReading *r, void *userdata)
{
    (void)userdata;
    ColorReading local = *r;

    char hex[8];
    ColorSensor_Rgb24ToHexString(local.rgb24, hex);

    const char *name = "UNKNOWN";
    switch (local.name) {
    case COLOR_BLACK:   name = "Black"; break;
    case COLOR_WHITE:   name = "White"; break;
    case COLOR_GRAY:    name = "Gray";  break;
    case COLOR_RED:     name = "Red";   break;
    case COLOR_ORANGE:  name = "Orange";break;
    case COLOR_YELLOW:  name = "Yellow";break;
    case COLOR_BROWN:   name = "Brown"; break;
    case COLOR_GREEN:   name = "Green"; break;
    case COLOR_CYAN:    name = "Cyan";  break;
    case COLOR_BLUE:    name = "Blue";  break;
    case COLOR_PURPLE:  name = "Purple";break;
    case COLOR_MAGENTA: name = "Magenta";break;
    default: break;
    }

    // Print a single line per sample; fflush to make it appear immediately.
    printf("%s  R:%3d G:%3d B:%3d   %-8s (%.0f%%)\n",
           hex, local.r, local.g, local.b, name, local.confidence * 100.0f);
    fflush(stdout);
}

int main(void)
{
    // Init hardware + driver
    if (ColorSensor_Init() != 0) {
        printf(stdout, "ColorSensor_Init failed\n");
        return EXIT_FAILURE;
    }

    ColorSensor_SetLightLevel(40);         // moderate onboard LED
    ColorSensor_SetSampleRateHz(10.0f);    // 10 Hz
    ColorSensor_SetHueBiasDeg(4.0f);

    // register the printing callback
    ColorSensor_RegisterCallback(test_cb, NULL);

    if (ColorSensor_Start() != 0) {
        printf(stdout, "ColorSensor_Start failed\n");
        ColorSensor_Shutdown();
        return EXIT_FAILURE;
    }

    sleep(15);

    // stop and cleanup
    ColorSensor_Stop();
    ColorSensor_Shutdown();

    return EXIT_SUCCESS;
}