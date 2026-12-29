# Source Code

This folder contains the Arduino code developed for the Predictive Maintenance System.

The program connects the different hardware components and manages their operations using the Arduino Nano. It processes vibration sensor inputs, controls the DC motor, and displays system information on the OLED screen.

## Code Functionality

- Initializes the connected hardware components.
- Reads vibration signals from the SW-420 sensor.
- Controls the DC motor through the L293D motor driver.
- Adjusts motor speed using PWM.
- Reads push-button inputs for motor control.
- Displays system status on the OLED display.
- Provides alerts when abnormal vibration conditions are detected.

## Hardware Interface

| Component | Purpose |
|---|---|
| Arduino Nano R3 | Main controller |
| SW-420 | Vibration detection |
| OLED Display | System monitoring |
| L293D | Motor control |
| Push Buttons | Motor speed selection |
| Buzzer | Audio alert |
| DC Motor | Machine simulation |

## Software Requirements

- Arduino IDE
- Adafruit SSD1306 Library (if used)
- Adafruit GFX Library (if used)

## How to Upload the Code

1. Open the `.ino` file in Arduino IDE.
2. Connect the Arduino Nano to your computer.
3. Select Arduino Nano under Tools → Board.
4. Select the appropriate COM port.
5. Install the required libraries.
6. Verify and upload the program.

## Project Notes

The source code is developed for the hardware configuration used in this project. Check the pin connections and component configuration before modifying the code.
