# Real-Time DC Motor Speed Control System (FreeRTOS)

> **Coursework Archive:** Originally completed in **December 2025** for **Embedded Systems Design class**. Uploaded to GitHub later for portfolio documentation.

A multithreaded, closed-loop DC motor speed controller built with **FreeRTOS** on an **Arduino UNO**. The system measures shaft RPM using an interrupt-driven infrared optocoupler, regulates motor speed with a rate-limited PID controller, accepts live target RPMs over Serial, and displays real-time status on a 16x2 LCD.

## Project Requirements (CE 320)
Implement closed-loop DC motor speed control using FreeRTOS with four concurrent threads:
1. Measure motor speed using a hardware sensor interrupt.
2. Accept user input for the desired speed.
3. Compute the difference between desired and measured speed to regulate the motor.
4. Display both desired and measured speed on an LCD.

## Hardware & Pinout
- **Microcontroller:** Arduino UNO
- **Motor Driver:** TB6612FNG Dual H-Bridge
- **Sensor:** IR Optocoupler + 20-slot encoder disc
- **Display:** 16x2 Parallel LCD

| Component | Pin(s) | Notes |
| :--- | :--- | :--- |
| IR Sensor (`PIN_IR`) | `D2` | `INPUT_PULLUP`, hardware interrupt on `FALLING` edge |
| Motor PWM (`PIN_PWMA`) | `D3` | PWM speed control |
| Motor Direction (`PIN_AIN1`, `PIN_AIN2`) | `D5`, `D6` | Fixed forward (`AIN1 = HIGH`, `AIN2 = LOW`) |
| Motor Standby (`PIN_STBY`) | `D7` | Pulled `HIGH` to enable driver |
| 16x2 LCD | `D13, D12, D11, D10, D9, D8` | `LiquidCrystal(RS, E, D4, D5, D6, D7)` |

## Software Architecture
The firmware runs four concurrent FreeRTOS tasks synchronized with a mutex (`xDataMutex`) to protect shared state (`measuredRPM`, `desiredRPM`, `pwmOutput`), plus a hardware ISR (`countPulse`) for encoder pulse counting:

| Task | Priority | Period | Responsibility |
| :--- | :---: | :---: | :--- |
| `TaskSpeedControl` | 3 (Highest) | 50 ms | Runs PID loop (`Kp=0.5, Ki=0.3, Kd=0.05`), enforces `MIN_PWM` (15), and rate-limits PWM changes (`±10` per cycle) |
| `TaskSpeedMeasure` | 2 | 100 ms | Atomically reads `pulseCount`, computes RPM, and applies exponential smoothing (`alpha = 0.3`) |
| `TaskUserInput` | 1 | 100 ms | Parses target RPM (`0–1000`) from the Serial Monitor |
| `TaskDisplay` | 1 | 500 ms | Updates the 16x2 LCD (`Des:` / `Cur:`) and prints telemetry to Serial |

## Dependencies
Install these libraries in the Arduino IDE Library Manager before compiling:
- **FreeRTOS** (`Arduino_FreeRTOS.h`)
- **PID** by Brett Beauregard (`PID_v1.h`)
- **LiquidCrystal** (built-in)

## Usage
1. Wire the Arduino UNO, TB6612FNG, IR sensor, and 16x2 LCD according to the pinout table above (using an external power supply for the motor with a common ground).
2. Open `motorspeedcontroller.ino` in the Arduino IDE and upload it to the Arduino UNO.
3. Open the **Serial Monitor** at **9600 baud**.
4. Enter a target speed between `0` and `1000` RPM to watch the controller regulate motor speed in real time.
