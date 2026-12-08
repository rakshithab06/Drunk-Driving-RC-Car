#include "config.h"
#include "motor/motor_control.h"
#include "sensors/ColorSensor.h"
#include "sensors/LineSensor.h"
#include <stdio.h>

int init_vehicle() {
  if (ColorSensor_Init() != 0)
    return -1;
  if (LineSensor_Init() != 0)
    return -1;
  if (MotorControl_Init() != 0)
    return -1;
  return 0;
}

int steer_vehicle() {
  ColorReading *color_reading = NULL;
  ColorSensor_GetLatest(color_reading);
  ColorName curr_color = color_reading->name;

  switch (curr_color) {
    case COLOR_RED:
      break;
    default:
      return -1;
  }

  int is_drifting;
  LineSensorSnapshot *line_reading = NULL;
  LineSensor_GetLatest(line_reading);
  int* line_sensors = line_reading->states;
  return -1;
}

int main() {
  if (init_vehicle() != 0) {
    printf("Vehicle failed to start!\n");
    return -1;
  }

  while (1) {
    if (steer_vehicle() == -1) {
      printf("error encountered while steering\n");
    }
  }
}
