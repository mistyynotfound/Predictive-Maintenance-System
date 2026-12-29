# Pin Connections

This document describes the hardware interfacing and pin connections used in the Predictive Maintenance System.

The Arduino Nano R3 acts as the central controller, communicating with the vibration sensor, OLED display, motor driver, and push buttons.

## 1. Arduino Nano Pin Configuration

| Component | Component Pin | Arduino Nano Pin |
|---|---|---|
| SW-420 Sensor | DO | D3 |
| OLED Display | SDA | A4 |
| OLED Display | SCL | A5 |
| L293D Motor Driver | EN1 / ENA | D9 |
| L293D Motor Driver | IN1 | D10 |
| L293D Motor Driver | IN2 | D11 |
| OFF Button | Output | D4 |
| Normal Mode Button | Output | D5 |
| Critical Mode Button | Output | D6 |

## 2. OLED Display Connections

The 0.96-inch OLED display communicates with the Arduino Nano using the I2C protocol.

| OLED Pin | Arduino Nano |
|---|---|
| VCC | 5V (as supported by the module) |
| GND | GND |
| SDA | A4 |
| SCL | A5 |

## 3. Vibration Sensor Connections

The SW-420 vibration sensor is connected to digital pin D3.

| SW-420 Pin | Arduino Nano |
|---|---|
| VCC | 5V |
| GND | GND |
| DO | D3 |

The sensor detects vibration events and sends digital signals to the Arduino for monitoring.

## 4. Motor Driver Connections

The L293D motor driver is used to control the DC motor.

| L293D Pin | Arduino Nano / Supply |
|---|---|
| EN1 (1,2EN) | D9 |
| IN1 | D10 |
| IN2 | D11 |
| VCC1 (Logic Supply) | 5V |
| VCC2 (Motor Supply) | External Motor Supply |
| GND | Common GND |
| OUT1, OUT2 | DC Motor Terminals |

## 5. Push Button Connections

| Button | Arduino Nano Pin | Function |
|---|---|---|
| OFF | D4 | Stops the motor |
| Normal Mode | D5 | Sets normal operating speed |
| Critical Mode | D6 | Sets critical operating speed |

## 6. Power Supply Considerations

- The Arduino Nano is powered through USB or an appropriate regulated supply.
- The DC motor uses an external power supply.
- The Arduino and motor driver must share a common ground.
- The motor supply voltage must be suitable for the motor and driver.

**Note:** The connections listed here represent the documented pin configuration. Verify the actual wiring and power connections before reproducing the circuit.
