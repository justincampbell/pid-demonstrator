# PID Demonstrator

A PID controller demonstrator for the Seeed Studio XIAO ESP32C3. Four potentiometers control Kp, Ki, Kd, and setpoint; a servo displays the simulated plant output.

## Project Structure

- `firmware/` — ESP32 firmware (ESP-IDF). Build and flash with `make` from this directory.
- `hardware/` — Carrier board schematic and PCB (atopile). Build with `ato build` from this directory.

## Pin Assignments

| XIAO Pin | GPIO | Function |
|----------|------|----------|
| A0/D0 | GPIO2 | Kp potentiometer (ADC1_CH2) |
| A1/D1 | GPIO3 | Ki potentiometer (ADC1_CH3) |
| A2/D2 | GPIO4 | Kd potentiometer (ADC1_CH4) |
| A3/D3 | GPIO5 | Setpoint potentiometer (ADC2_CH0) |
| D4 | GPIO6 | Servo PWM output |
