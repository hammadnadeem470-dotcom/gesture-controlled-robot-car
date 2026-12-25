# Gesture-controlled robot car

A handheld ESP32 reads an MPU6050 motion sensor. The robot's STM32F407 converts single-byte steering commands into PWM and direction signals for two motors through a TB6612FNG.

## Integration status

The two firmware snapshots use different Bluetooth protocols. The ESP32 sketch uses BLE service FFE0 and characteristic FFE1. The HC-06 in the receiver notes uses Bluetooth Classic SPP. These versions cannot communicate through that module as written.

To keep the HC-06, replace the ESP32 BLE transport with a Classic SPP client on a compatible ESP32. Alternatively, use a BLE-to-UART bridge supporting those UUIDs and set its address in the sketch. The included address is a placeholder.

## Start here

1. Follow the [receiver setup and wiring notes](stm32/README.txt) with an existing STM32F407 Standard Peripheral Library project in IAR. The vendor libraries and startup files are external dependencies.
2. Test the [receiver state machine](stm32/main.c) independently with the wheels raised. Send ASCII F (forward), B (backward), L (left), R (right) or S (stop) over UART4. Check that motion stops when commands cease for 500 ms.
3. Open the [controller sketch](ESP32_Gesture_Controller/ESP32_Gesture_Controller.ino) in Arduino IDE with ESP32 core 4.0.x. The sensor uses SDA GPIO21, SCL GPIO22 and I2C address 0x68. Hold the sensor still during calibration.
4. Once both ends use the same transport, check neutral stop, all four directions and link loss before floor testing.

These source snapshots have not been built or tested together. No license has been selected.
