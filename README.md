# Ultrasonic Servo Radar with Approach Tracking & Voice Alerts

An interactive ultrasonic radar system that sweeps a servo-mounted ultrasonic distance sensor across an arc, streams real-time `angle,distance` telemetry over USB Serial to a Python (`pygame`) radar display with approach tracking and offline text-to-speech (`pyttsx3`) announcements, and drives proximity LED/buzzer alerts on the microcontroller.

## Features

* **Servo-Swept Ultrasonic Scanning:** Rotates a servo motor back and forth (`10°` to `180°`) while measuring range via an ultrasonic sensor (e.g., HC-SR04) and transmitting `angle,distance` lines over Serial.
* **Radar Visualization & Approach Tracking:** Renders a polar radar sweep in `pygame` with red detection sectors, green outer echo arcs, trajectory trails, and radial approach velocity tracking—including a simulated motor/sensor fallback mode when hardware is not connected.
* **Continuous Voice Announcements:** Uses `pyttsx3` in a background thread to announce `"Target has been identified"` when a target is detected and `"Target approaching, <distance> centimeters"` at intervals as a tracked target moves closer, remaining silent when no target is present.
* **Proximity LED & Buzzer Escalation:** Keeps a green LED on in the safe zone (`> 15 cm`) and switches to distance-scaled blinking/beeping in the close zone (`<= 15 cm`), ticking and beeping faster as distance decreases.

## Hardware & Pinout (Arduino Uno)

| Component | Pin | Notes |
| :--- | :--- | :--- |
| **Servo Signal (`s1`)** | `D3` | PWM-capable pin; use an external 5V supply sharing `GND` for larger servos |
| **Red LED (`red_led`)** | `D4` | Close-zone visual alert |
| **Green LED (`green_led`)** | `D5` | Safe-zone indicator |
| **Buzzer (`Buzzer`)** | `D6` | Proximity audio alert |
| **Ultrasonic TRIG (`trigPin`)** | `D9` | Trigger pulse output |
| **Ultrasonic ECHO (`echoPin`)** | `D10` | Echo pulse input |

> **Porting to ESP32 / ESP8266:** Avoid GPIO 6, 9, and 10 (connected to internal SPI flash on standard ESP boards), use `ESP32Servo` on ESP32, and add a voltage divider (`1 kΩ` / `2 kΩ`) on the 5V `ECHO` line so it stays within 3.3V logic limits.

## Project Structure

* `arduino/ultrasonic_radar.ino` — Servo sweep, ultrasonic distance calculation (`calDist()`), LED/buzzer proximity control, and `angle,distance` serial output.
* `python/radar_display.py` — `pygame` radar UI, sector clustering, approach tracking, simulated sweep fallback, and `pyttsx3` voice announcer.

## Setup & Usage

### 1. Arduino Firmware
1. Open the Arduino sketch in the Arduino IDE and select your board and COM port.
2. Upload the sketch to the microcontroller.
3. Close the Arduino Serial Monitor before launching the Python script so the serial port is available.

### 2. Python Radar Display
1. Install the required dependencies:
   ```bash
   pip install pyserial pygame pyttsx3
