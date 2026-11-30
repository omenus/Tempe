# Tempe

Based on library from https://github.com/RaemondBW/esp32-ant

# Connection schema

![ESP32-C3 connection schema](esp32c3-DS.png)

# Description

`Tempe/src/main.cpp` is the main firmware entry point for the ESP32-C3 project. It initializes the board and required peripherals, configures the communication interfaces, and sets up the ESP32-ANT library used for the device’s wireless functionality. The application then enters a continuous loop to read inputs, process data, update system state, and transmit or log results. In short, this file is the central control logic that connects the ESP32-C3 hardware with the project’s application behavior.


# Testing on watch

![Winter test on watch](tempe-on-fenix9.png)