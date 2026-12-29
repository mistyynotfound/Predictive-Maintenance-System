# Predictive Maintenance System

## About the Project

Machines are an important part of almost every industry, and unexpected machine failures can lead to downtime, increased maintenance costs, and interruptions in production.

To understand how these problems can be identified early, I developed a **Predictive Maintenance System** as a hardware-based project. The system monitors machine vibrations and provides real-time feedback about the motor's operating condition.

Using an Arduino Nano, vibration sensor, OLED display, and motor driver, the project demonstrates how basic sensor-based monitoring can help identify unusual machine behaviour and make maintenance more efficient.

## Objectives

- To monitor motor vibrations in real time.
- To identify abnormal vibration patterns.
- To display sensor readings and motor status on an OLED display.
- To control motor operation using push buttons.
- To understand the practical implementation of sensor interfacing and embedded systems.

## Hardware Components

- Arduino Nano R3
- SW-420 Vibration Sensor
- 0.96-inch OLED Display (I2C)
- L293D Motor Driver
- DC Motor (FA-130)
- Push Buttons
- Buzzer and LED
- External Motor Power Supply
- Breadboard and Jumper Wires

## Working Principle

The system uses an SW-420 vibration sensor to detect vibrations produced by the running motor. The sensor sends signals to the Arduino Nano, which processes the input and monitors the motor's vibration condition.

The OLED display provides information about the system status, while push buttons allow the user to control the motor at different operating conditions.

The system is designed to identify excessive vibration and provide an indication when the monitored condition crosses the defined threshold.

## Key Features

- Real-time vibration monitoring.
- OLED-based status display.
- Manual motor speed control through push buttons.
- Different motor operating modes.
- Visual and audio alerts for abnormal conditions.
- Sequential system initialization for stable operation.

## Software and Tools

- Arduino IDE
- Embedded C/C++
- Arduino libraries for OLED interfacing

## Project Learning

Working on this project helped me understand how individual hardware components communicate and work together in an embedded system. I also gained practical experience with sensor interfacing, motor control, PWM signals, OLED communication, and troubleshooting hardware-related issues.

One of the important challenges was achieving stable motor operation while using an external power supply and multiple interfaced components.

## Future Scope

- Integration of IoT for remote monitoring.
- Data logging and performance analysis.
- Machine learning-based vibration analysis.
- Early fault detection using vibration patterns.
- Development of a more advanced industrial monitoring system.

## Repository Structure

- `Code/` – Arduino source code.
- `Hardware/` – Circuit diagrams and component details.
- `Assignment/` – Academic assignment and related work.
- `Images/` – Project photographs and implementation results.

---

**Note:** This project is developed as a learning-oriented implementation of predictive maintenance concepts, with scope for further improvements in automated fault detection and condition monitoring.
