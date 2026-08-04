# 🤖 Intelligent RFID-Based Line Follower Robot

An ESP32-based autonomous line-following robot developed for the IEEE RAS SBC GECT – PRIM.E Chapter II competition. The robot uses PID control, RFID-based task execution, and a non-blocking state machine to perform autonomous navigation and dynamic task execution.

## 🚀 Features

- PID-based line following using an 8-sensor IR array
- RFID tag-based command execution
- Autonomous junction detection and navigation
- Left, right, and straight path selection
- Reverse navigation mode
- Dead-end detection and automatic recovery
- OLED display for real-time status updates
- RGB LED and buzzer feedback
- Persistent sensor calibration using ESP32 Preferences
- Fully non-blocking state machine architecture

## 🛠️ Hardware Used

- ESP32 DevKit V1 (38-pin)
- RLS-08 8-Channel IR Sensor Array
- MFRC522 RFID Reader
- DRV8833 Motor Driver
- SSD1306 OLED Display
- DC Geared Motors
- RGB LED
- Buzzer
- Rear IR Sensor
- Push Button

## 💻 Software & Libraries

- Arduino IDE
- Embedded C++
- SPI
- MFRC522
- Adafruit GFX
- Adafruit SSD1306
- Preferences
- WiFi (disabled during execution)

## ⚙️ Functionalities

- High-speed PID line following
- RFID UID-based command mapping
- Automatic junction handling
- 360° rotation commands
- Timed stop operations
- Reverse line-following mode
- LED sequence execution
- Melody playback
- OLED status monitoring
- Dead-end recovery mechanism

## 📂 Project Structure

```
LineFollower/
│── LineFollower.ino
│── README.md
```

## ▶️ Getting Started

1. Open the project in Arduino IDE.
2. Install all required libraries.
3. Select the ESP32 development board.
4. Upload the firmware to the ESP32.
5. Calibrate the IR sensors (hold the button during boot).
6. Place the robot on the track and press the start button.

## 📌 Applications

- Robotics competitions
- Autonomous navigation
- Embedded systems learning
- PID control demonstrations
- RFID-based automation

## 👨‍💻 Authors

Developed as part of the **IEEE RAS SBC GECT – PRIM.E Chapter II** robotics competition.
