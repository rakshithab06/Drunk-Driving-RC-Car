# Drunk Driving RC Car (Line Following Robot)

Autonomous RC Car - Traffic-Aware Line-Following Robot (Embedded Linux, CSC615)

A self-driving RC car capable of autonomous navigation using embedded Linux systems.

## Team

This is a team project by:

- Carlos Michael Rodriguez-Malak
- Rakshitha Babu
- Kaitlyn Ashby
- Jia Jun Yang

## Overview

The car follows a black line using multiple line sensors, detects colours and executes specific behaviours, avoids obstacles using ultrasonic sensors, and recovers and returns to the track after detours. It operates fully autonomously using custom control logic.

## Key Features

- Line Following: 7 line sensors for detection, with differential motor control for steering and adaptive turning based on sensor positioning.
- Colour Detection: RGB sensor classifies colours via thresholds. Red means stop for a fixed duration, and green is a start/stop trigger.
- Obstacle Avoidance: Ultrasonic sensors detect objects ahead. The car reroutes by turning and tracing around obstacles, and returns to the track when the line is detected again.
- Autonomous Operation: A main control loop reads sensor input and determines movement, with no manual control during a run.

## Hardware Components

- Raspberry Pi Zero
- WaveShare Motor HAT
- DC motors
- Ultrasonic sensors (HC-SR04)
- Line sensors (TCRT5000), 7 total
- RGB colour sensor (TCS34725)
- 9V battery and portable battery
- Custom 3D-printed mounts
- Proto board for soldered connections

## Software

- C programming
- pigpio for GPIO control
- Linux I2C interface (`linux/i2c-dev.h`)
- PWM motor control
- WaveShare Motor HAT drivers (modified)
- TCS34725 sensor libraries
- Standard C libraries: `signal.h`, `unistd.h`, `math.h`, `stdatomic.h`

## System Architecture

The system uses a modular approach:

- Sensor Module: reads line, colour, and distance data.
- Motor Module: controls speed and direction using PWM.
- Main Control Loop: processes sensor input and determines movement.

Control flow:

1. Initialise all hardware components.
2. Wait for start signal (button / green detection).
3. Enter a continuous loop: read all sensors, process environment conditions, and adjust motor speeds accordingly.
4. Stop when the end condition is met.
5. Clean up GPIO resources.

## Hardware Configuration

### Pin Assignments

Button: physical pin 18, pigpio pin 24.

Line sensors (7 total): pins 5, 27, 22, 10, 9, 11, 6.

Ultrasonic sensors:

- Front sensor: trigger pin 26, echo pin 19.
- Left sensor: trigger pin 16, echo pin 20.

Colour sensor: SDA pin 2, SCL pin 3.

## Build Design

- Multi-layer chassis: bottom layer holds the motors and wheels, middle layer holds the battery, and top layer holds the Raspberry Pi and motor controller.
- Custom mounts for sensors ensured alignment and stability.
- Clean wiring was achieved using a soldered proto board.

## Challenges and Solutions

- Hardware constraints: the initial 3D design exceeded printer size, so the build switched to a prebuilt chassis, and adapted to different motor configurations.
- Motor issues: encoder-based motors were incompatible with the design, so the build reverted to TT motors with no encoder feedback, and the algorithm was adjusted to rely solely on PWM control.
- Sensor accuracy: an initial 5 sensors caused false readings, so the count was expanded to 7 sensors for improved reliability.
- Hardware failures: a motor burned due to excessive speed and was replaced, and a Raspberry Pi was damaged due to metal contact, so the build switched to a Pi Zero.
- Testing limitations: restricted lab access meant a custom test track was built, and networking and display issues slowed debugging.
- Mechanical issues: the car stuck on track seams. This was addressed by increasing the power supply, adjusting the sensor casing, and making manual track adjustments.

## What Worked Well

- Parallel testing using multiple Raspberry Pi boards.
- Adaptability to unexpected hardware and software challenges.
- Teamwork under time constraints.

## Full Report

For full documentation and diagrams, see the complete report: `docs/AutonomousCarReport.pdf`

## Future Improvements

- Add encoder-based motor feedback for precision control.
- Improve obstacle avoidance with path planning.
- Optimise sensor fusion for smoother navigation.
- Add a wireless monitoring and debugging interface.

## Files

- `main.c` - main control loop
- `config.h` - configuration
- `camera/` - colour and distance code
- `motor/` - motor control, Motor HAT, I2C, and encoder code
- `sensors/` - colour, line, and ultrasonic sensor code
- `lineSensorTesting/` - line sensor test code
- `docs/AutonomousCarReport.pdf` - full project report
