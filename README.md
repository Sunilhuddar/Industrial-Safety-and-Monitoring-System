# Industrial Safety and Monitoring System

## Project Overview

An embedded monitoring and control prototype based on the STM32F103C8T6 and ESP32-CAM. The system combines environmental sensor acquisition, local output control, UART telemetry and a Wi-Fi dashboard with live camera streaming.

## Key Features

- Real-time temperature, humidity, gas, flame and surface moisture monitoring.
- Automatic temperature-based relay control with hysteresis.
- Manual and automatic operating modes for relay 2.
- Local OLED display, buzzer and LED status indicators.
- Binary UART telemetry with XOR checksum validation.
- Wi-Fi dashboard with sensor graphs, runtime event log and system settings.
- OV2640 live video streaming.
- Wi-Fi station mode with fallback access point.

## System Architecture

```mermaid
flowchart LR
    S[Environmental Sensors] --> MCU[STM32F103C8T6]
    MCU --> O[OLED and Status Indicators]
    MCU --> R[Relay Outputs and Buzzer]
    MCU <-->|UART 115200 8N1| ESP[ESP32-CAM]
    CAM[OV2640 Camera] --> ESP
    ESP <-->|Wi-Fi HTTP| UI[Monitoring Dashboard]
```

## Hardware Components

| Component | Purpose |
|---|---|
| STM32F103C8T6 Blue Pill | Sensor acquisition and output control |
| ESP32-CAM AI-Thinker | Wireless dashboard and telemetry |
| OV2640 | Live camera stream |
| DHT11 | Temperature and humidity |
| MQ-2 | Gas and smoke detection |
| Flame sensor | Flame detection |
| Surface moisture sensor | Surface moisture detection |
| SSD1306 OLED | Local monitoring |
| Two-channel relay module | External load control |
| Buzzer and status LEDs | Local alerts |

## Working Principle

The STM32 reads environmental sensors and controls local outputs. The ESP32-CAM exchanges telemetry and control commands over UART and provides the Wi-Fi interface.

### STM32 Pin Configuration

| Peripheral | Pin |
|---|---|
| DHT11 | PA0 |
| MQ-2 analog input | PA1 |
| Flame sensor | PA2 |
| Relay 1 | PA3 |
| Relay 2 | PA4 |
| Buzzer | PA5 |
| Surface moisture sensor | PA7 |
| UART TX / RX | PA9 / PA10 |
| Green / red LED | PB0 / PB1 |
| OLED SCL / SDA | PB6 / PB7 |

Connect STM32 PA9 to ESP32-CAM GPIO13, and PA10 to GPIO14. Connect common ground. Verify module logic levels and use a suitable voltage divider for the MQ-2 analog output.

### Communication Protocol

| Parameter | Value |
|---|---|
| Protocol | UART |
| Baud rate | 115200 |
| Frame configuration | 8N1 |
| Telemetry | 13-byte packed binary frame |
| Start marker | 0xAA |
| Integrity check | XOR checksum |

The telemetry frame contains the start marker, temperature, humidity, MQ-2 ADC value, system flags and checksum. Text commands from the ESP32-CAM select operating mode and control relay 2.

### Control Logic

| Function | Implementation |
|---|---|
| Relay 1 | ON at 29.4 °C or above; OFF at 28.9 °C or below |
| MQ-2 | Raw ADC threshold of 2345; not calibrated gas concentration |
| Relay 2 | Automatic flame response or manual control |
| Dashboard | HTTP port 80 |
| Camera stream | HTTP port 81 |

### Web Dashboard

The interface includes a main monitoring page, live sensor graphs, runtime event log, network settings and system architecture information.

## Firmware and Documentation

| Resource | Link |
|---|---|
| STM32F103C8T6 firmware | [STM32F103C8T6.ino](Firmware/STM32F103C8T6/STM32F103C8T6.ino) |
| ESP32-CAM firmware | [ESP32CAM.ino](Firmware/ESP32CAM/ESP32CAM.ino) |
| Pin connections and working | [System documentation](Documentation/System-Documentation.txt) |

## Repository Structure

```text
Firmware/
  ESP32CAM/ESP32CAM.ino
  STM32F103C8T6/STM32F103C8T6.ino
Documentation/
  System-Documentation.txt
images/
  hardware/hardware-prototype.jpeg
  web-dashboard/image1.jpeg through image5.jpeg
README.md
```

## Project Images

### Hardware Prototype

<p align="center">
  <img src="images/hardware/hardware-prototype.jpeg" alt="Industrial monitoring hardware prototype" width="45%">
</p>

### Web Dashboard

### Main Monitoring Dashboard

![Main Monitoring Dashboard](images/web-dashboard/image2.jpeg)

### Live Sensor Graphs

![Live Sensor Graphs](images/web-dashboard/image3.jpeg)

### System Event Log

![System Event Log](images/web-dashboard/image1.jpeg)

### System Settings

![System Settings](images/web-dashboard/image5.jpeg)

### System Architecture

![System Architecture](images/web-dashboard/image4.jpeg)

[View all project images](images/)

## Project Output Video

### System Demonstration

https://github.com/user-attachments/assets/22aff1dd-0b9e-452b-852a-83b170d1637f

## Development and Setup

- Arduino IDE and STM32/ESP32 board support packages
- ST-LINK V2
- Embedded C/C++
- DHT, Adafruit GFX and Adafruit SSD1306 libraries
- UART, I2C, ADC, GPIO and Wi-Fi HTTP

Replace Wi-Fi placeholders and change the default fallback AP password before deployment. Keep real network credentials out of public source code.

## Project Scope

This is an educational engineering prototype. It has not been certified for industrial fire protection or safety-critical deployment.
