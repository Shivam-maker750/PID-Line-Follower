# PID Line Follower Robot

An ESP32-based line-following robot using an eight-channel RLS-08 IR sensor array, L298N motor driver and PID steering control.

## Features
- Eight-sensor line position detection
- Differential PWM motor speed control
- PID-based steering correction
- Black stop-box detection
- Automatic stop when the line is lost
- Serial sensor diagnostics

## Components
- ESP32
- RLS-08 digital IR sensor array
- L298N motor driver
- Two DC geared motors
- Robot chassis and power supply
- 2*N20 Motors


## Pin Configuration
| Component | ESP32 GPIO |
|---|---|
| Sensors 1–8 | 13, 35, 14, 25, 27, 26, 33, 32 |
| ENA, IN1, IN2 | 5, 18, 19 |
| ENB, IN3, IN4 | 23, 21, 22 |

## Circuit Diagram
[View the ESP32, L298N, RLS-08 and N20 motor wiring diagram](lfr-circuit-diagram.pdf)


## PID Parameters
- Kp = 25
- Ki = 0
- Kd = 15
- Base PWM = 170

The controller calculates the weighted line position and adjusts the left and right motor speeds to follow the track. With Ki set to zero, this configuration operates as a PD controller.

## Project Files
- [ESP32 Firmware](PID_Line_Follower.ino)
- [PID Controller](LineFollowerPID.h)
- [C++ Controller Tests](pid_test.cpp)

## Controller Test Results
![PID controller output](pid-controller-test.png)

The controller passed 512 sensor-pattern and polarity checks. The revised AI-assisted firmware retains the original pin configuration and requires physical calibration and testing. Motor movement is disabled by default until configured.

## Technologies
ESP32 | Embedded C++ | Arduino IDE | PID Control | Robotics
