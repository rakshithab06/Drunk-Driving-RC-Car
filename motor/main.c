
#include <stdio.h>
#include <unistd.h>
#include <pigpio.h>
#include <stdbool.h>
#include "../sensors/echoSensor.h"    // echo sensor ObjectDetect();
#include "i2c.h"           // your i2c layer
#include "motor_hat.h"     // your motor hat functions
#include "encoder.h"
#include "motor_control.h"

int main(void) {
    // 1) Initialize pigpio (required for SPI and gpioTick)
    if (gpioInitialise() < 0) {
        printf("pigpio init failed\n");
        return 1;
    }

    // 2) Initialize encoders (opens SPI CE0 and CE1 and configures LS7366R)
    if (Encoder_Init() != 0) {
        printf("Encoder_Init failed\n");
        gpioTerminate();
        return 1;
    }

    // 3) Initialize motor hat over I2C
    I2CDevice dev;
    // Motor_Init will open /dev/i2c-1 and set address
    Motor_Init(&dev, 0x40);

    // 4) Initialize motor control subsystem with device handle

    MotorControl_Init(&dev);

    // ensure PCA9685 freq set; motor_control will also call a default, but set it here too
    Motor_SetPWMFreq(&dev, 4095);



    /* --- RUN MOTOR FOR 5 SECONDS --- */
    //Motor_Backward_A(&dev, 100);
    //Motor_Backward_B(&dev, 100);

    // 4) Initialize motor control subsystem with device handle
    MotorControl_Init(&dev);

    // 5) Init drive convenience
    //Drive_Init();

    //MotorControl_Set_Target_RPM(200,200);    // (motor_A, motor_B)
    printf("Starting drive test: forward at 200 RPM for 5 seconds\n");

    // command the vehicle to drive forward at 200 RPM
    //Drive_Forward(4095);// testing drive
    //usleep(4000000); // 4 second sleep
    //Drive_TurnLeft(400); // motors should move oppisite
    // run loop: update controller every 100 ms
    for (int i = 0; i < 50; ++i) 
    {  

        Forward(1500);

        
        //MotorControl_Update();
        // print diagnostics
        double rA = MotorControl_GetRPM_A();
        double rB = MotorControl_GetRPM_B();
        printf("loop %02d: RPM A=%.1f  RPM B=%.1f\n", i, rA, rB);

        usleep(100000); // 100 ms
    }
    /*
    for (int i = 0; i < 30; ++i) {
        //MotorControl_Set_Target_RPM(0, 0); // B left , A right
        Backup(1500);
        //MotorControl_Update();
        // print diagnostics
        double rA = MotorControl_GetRPM_A();
        double rB = MotorControl_GetRPM_B();
        printf("loop %02d: RPM A=%.1f  RPM B=%.1f\n", i, rA, rB);

        usleep(100000); // 100 ms
    }
    */

    // stop
    Stop();

    // cleanup
    Encoder_Close();
    gpioTerminate();
    printf("Test complete, exiting.\n");
    return 0;
}
