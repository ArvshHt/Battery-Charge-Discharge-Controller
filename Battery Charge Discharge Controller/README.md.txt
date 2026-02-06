# Battery Charge–Discharge Control System

This project implements a battery charge and discharge control system based on the STM32F411 microcontroller.
The system supports manual charge/discharge modes as well as automatic charge–discharge cycling.

## Hardware
- STM32 NUCLEO-F411RE (final board: STM32F411RET6)
- Electronic Load Tester
- Relay-based charge/discharge switching
- 16x2 LCD (HD44780 compatible)
- LM35 temperature sensor

## Software
- Language: C
- IDE: Keil µVision
- HAL Library (STM32)

## Features
- OVP / LVP protection
- Automatic cycle counting
- UART-based GUI communication
- UART-based Load Tester control
- Local status display via LCD

## Repository Structure
