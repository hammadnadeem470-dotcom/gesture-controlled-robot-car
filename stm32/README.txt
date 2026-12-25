GESTURE-CONTROLLED ROBOT CAR — STM32 RECEIVER
STM32F407G-DISC1 | IAR EWARM 9.50.2 + STM32 SPL

1. WIRING
HC-06 TXD -> STM32 PC11 (UART4 RX)
HC-06 RXD -> STM32 PC10 (UART4 TX)
HC-06 VCC -> regulated 5 V only if the HC-06 breakout supports that input
HC-06 GND -> common GND

TB6612FNG:
AIN1 -> PE13
AIN2 -> PE15
BIN1 -> PB11
BIN2 -> PB13
PWMA -> PE9  (TIM1_CH1)
PWMB -> PE11 (TIM1_CH2)
STBY -> PE7
VCC  -> STM32 labelled 3V logic pin
GND  -> common GND
VM   -> a supply appropriate for the actual TT motor voltage/current ratings
AO1/AO2 -> left motor terminals
BO1/BO2 -> right motor terminals

STM32 5V -> regulated 5.0 V; STM32 GND -> common GND.
All car-side grounds must be common, including the buck converter.
Keep the handheld ESP32/MPU6050 electrically separate (wireless link).
Do not use an unknown or unprotected series lithium-ion pack.
Do not feed 7 V to 3–6 V motors; PWM does not establish overvoltage safety.
Verify motor voltage/current, polarity, and rail voltages before connecting.

2. IAR SETUP
Use your existing working STM32F407 SPL project/template, not a HAL or CubeMX project.
Back up the existing project first. Replace its application main.c with the provided main.c.
Copy bluetooth.c, bluetooth.h, motor_driver.c and motor_driver.h into the application folder.
In IAR Workspace, right-click the application group -> Add -> Add Files... -> select bluetooth.c and motor_driver.c.
Remove the previous car.c from the build (right-click its project entry -> Remove); car.h is no longer used.
Do not compile the old car.c along with the new modular firmware.
Add main.c only if not already present. A header may be added for browsing, not for compiling.
Ensure only ONE main.c defines main().
Under Project -> Options -> General Options -> Target, verify STM32F407VG.
Under Project -> Options -> C/C++ Compiler -> Preprocessor, retain the existing CMSIS and SPL
include directories and device symbols (STM32F40_41xxx for typical SPL v1.8.x).
USE_STDPERIPH_DRIVER is appropriate when the template includes stm32f4xx_conf.h.
Ensure these SPL driver source files are already part of the project (add any missing once):
  stm32f4xx_gpio.c
  stm32f4xx_rcc.c
  stm32f4xx_tim.c
  stm32f4xx_usart.c
Keep the matching IAR startup assembly, system_stm32f4xx.c, linker config, CMSIS files,
and the existing SPL/CMSIS headers from your working project.
No custom interrupt handler, HAL, CubeMX, or misc.c is required by this application.
This firmware uses TIM1, TIM2 and UART4; do not keep conflicting peripheral initializations.
Select Project -> Make (F7). Resolve any missing headers via the existing SPL include paths.
Use Project -> Download and Debug (Ctrl+D) and Go (F5).
Disconnect programming USB before applying external 5 V unless board power isolation is verified.

3. APPLICATION STATE MACHINE
main.c contains the explicit CarState enum, command switch, movement state actions,
transition rules, timebase, and stale-command watchdog. bluetooth.c handles UART only;
motor_driver.c handles GPIO, motor direction, standby, and PWM only. Header files
declare public interfaces; implementation belongs in the .c source files.
The car always starts in STOP. F/B/L/R request movement, S requests STOP.
Every direction change passes through STOP for at least 50 ms before moving again.
A receive error, unrecognized byte, or 500 ms timeout requests STOP.

4. BLUETOOTH PROTOCOL
UART4, PC10/PC11, 9600 baud (verify module), 8 data bits, no parity, 1 stop bit.
HC-06 uses Bluetooth Classic SPP, not BLE. A compatible ESP32 Bluetooth Classic client
must send single ASCII command bytes continuously, roughly every 100 ms:
F = forward; B = backward; L = pivot left; R = pivot right; S = stop (neutral).
Lowercase letters are accepted. CR/LF are ignored; other invalid bytes stop the car.
Default speed: 70% drive and 60% turns. A 500 ms receive timeout stops motors.
The firmware never moves automatically on power-up.
An Android Classic Bluetooth serial terminal can test each command. A single F will only
move briefly (~500 ms); repeat F every 100 ms to continue. Send S to stop.

5. TESTING
Lift the car so wheels cannot contact the ground. Confirm appropriate motor voltage and current.
Optionally fit a 10 kOhm pull-down between PE7/STBY and GND for a defined disabled state at reset.
Check that motors are stopped when the STM32 starts.
Pair the phone with HC-06 and try repeating F, then S; repeat for B, L, R.
If a wheel spins in the wrong direction, power down and exchange that motor's wires,
or set its LEFT_REVERSED / RIGHT_REVERSED to 1 in motor_driver.c, then rebuild.
If movement stops after half a second, this is the deliberate communication timeout.
If UART data is missing, verify crossed TX/RX, common ground, and HC-06 baud.
Change BT_BAUD_RATE in bluetooth.c if your HC-06 has a non-default baud.
Adjust DRIVE_SPEED and TURN_SPEED in main.c only after safe motor-supply verification.
A new direction begins only after a 50 ms coast interval. Stop is by STBY disable (coast).
This is application source for your existing SPL project, not a standalone IAR project,
and has not been compiled with your local IAR installation or tested on your physical car.
