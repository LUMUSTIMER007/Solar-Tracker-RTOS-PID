# Autonomous Solar Panel Control System

## Overview
A low-level embedded systems project utilizing an ATmega328P microcontroller to autonomously track a light source. To ensure high-efficiency execution, standard blocking functions (`delay()`) were completely avoided in favor of an RTOS-style, multi-frequency hardware timer architecture. The system features a custom-tuned PID controller designed to achieve precise targeting with **minimal overshoot**.

Copyright 2026 Shanandha Aakash M S

## Hardware Architecture
* **Microcontroller:** ATmega328P (Simulino Uno)
* **Sensors:** Dual Light Dependent Resistors (LDRs) mapped via internal ADC multiplexing.
* **Actuator:** DC Motor with internal potentiometer feedback.
* **Logic Optimization:** 74HC139 Active-Low Decoder routing error states to a diode-steered LED matrix.

## Software Architecture
The system operates on four independent, non-blocking execution loops driven by hardware interrupts:
* **20Hz Sensor Loop:** Samples analog data and computes the spatial target vector using real-time trigonometry.
* **100Hz Control Loop:** Calculates the positional error and executes a custom Proportional-Integral-Derivative (PID) algorithm. Drives the motor via Timer1 10-bit Fast PWM.
* **4Hz Diagnostics Loop:** Executes direct `PORTD` manipulation to output binary error states to the hardware decoder.
* **1Hz Telemetry Loop:** Transmits real-time system states via the hardware UART peripheral.

## Control Theory & Simulation
Instead of empirical or trial-and-error tuning, the DC motor plant was mathematically modeled in MATLAB Simulink. The PID controller was tuned in the s-domain to extract precise gains ($K_p = 3.328$, $K_i = 0.767$, $K_d = 2.050$). This model-based design guarantees a critically damped mechanical response, ensuring the solar panel parks exactly on the sun's angle with **minimal overshoot** and zero steady-state oscillation. 

## Verification
This project was modeled and verified using Proteus 8 Professional.
1. Open the `.pdsprj` file in Proteus.
2. Compile the source code to generate the `.hex` payload and link it to the ATmega328P component.
3. Adjust the light source intensities. The motor will smoothly acquire the new target angle while the LED matrix dynamically reflects the absolute tracking error.

### Simulation & Tuning Results
![Proteus Schematic](Schematic.png)
![Simulink PID Response](PID_Response.png)