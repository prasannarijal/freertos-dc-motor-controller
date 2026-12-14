/*
 * Closed-Loop DC Motor Speed Controller (FreeRTOS)
 * Course:   CE 320 - Embedded Systems Design (Fall 2025)
 * Hardware: Arduino UNO, TB6612FNG Dual H-Bridge, IR Optocoupler, 16x2 LCD
 * Pinout:   D3=PWMA, D5=AIN1, D6=AIN2, D7=STBY, D2=IR Sensor, D8-D13=LCD
 */

#include <Arduino_FreeRTOS.h>
#include <semphr.h>
#include <PID_v1.h>
#include <LiquidCrystal.h>

// Hardware pin assignments
#define PIN_PWMA    3
#define PIN_AIN1    5
#define PIN_AIN2    6
#define PIN_STBY    7
#define PIN_IR      2

// System parameters
#define SLOTS_PER_REVOLUTION  20
#define MIN_PWM               15
#define MAX_RPM               1000

// PID controller gains
double Kp = 0.5;
double Ki = 0.3;
double Kd = 0.05;

// Shared state across ISR and FreeRTOS tasks
volatile unsigned long pulseCount = 0;
double measuredRPM = 0;
double desiredRPM = 0;
double pwmOutput = 0;
double smoothedRPM = 0;

SemaphoreHandle_t xDataMutex;
PID motorPID(&measuredRPM, &pwmOutput, &desiredRPM, Kp, Ki, Kd, DIRECT);
LiquidCrystal lcd(13, 12, 11, 10, 9, 8);

// FreeRTOS task prototypes
void TaskSpeedMeasure(void *pvParameters);
void TaskSpeedControl(void *pvParameters);
void TaskUserInput(void *pvParameters);
void TaskDisplay(void *pvParameters);

// Hardware ISR: increment count on each encoder slot pass
void countPulse() {
    pulseCount++;
}

void setup() {
    Serial.begin(9600);
    while (!Serial) { ; }

    lcd.begin(16, 2);
    lcd.clear();

    // Configure motor driver pins for forward rotation
    pinMode(PIN_PWMA, OUTPUT);
    pinMode(PIN_AIN1, OUTPUT);
    pinMode(PIN_AIN2, OUTPUT);
    pinMode(PIN_STBY, OUTPUT);

    digitalWrite(PIN_STBY, HIGH);
    digitalWrite(PIN_AIN1, HIGH);
    digitalWrite(PIN_AIN2, LOW);

    // Attach falling-edge interrupt for IR optocoupler
    pinMode(PIN_IR, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(PIN_IR), countPulse, FALLING);

    // Initialize PID controller
    motorPID.SetMode(AUTOMATIC);
    motorPID.SetOutputLimits(0, 255);
    motorPID.SetSampleTime(100);

    // Mutex to guard shared speed/PWM variables
    xDataMutex = xSemaphoreCreateMutex();

    Serial.println(F("================================"));
    Serial.println(F("  Motor Speed Control - FreeRTOS"));
    Serial.println(F("================================"));
    Serial.println(F("Enter desired RPM (0-1000):"));
    Serial.println();

    // Launch the four concurrent RTOS tasks
    xTaskCreate(TaskSpeedMeasure, "Measure",  128, NULL, 2, NULL);
    xTaskCreate(TaskSpeedControl, "Control",  128, NULL, 3, NULL);
    xTaskCreate(TaskUserInput,    "Input",    128, NULL, 1, NULL);
    xTaskCreate(TaskDisplay,      "Display",  128, NULL, 1, NULL);
}

// Empty loop: FreeRTOS scheduler handles execution
void loop() {}

// Task 1: Sample encoder pulses every 100 ms and compute smoothed RPM
void TaskSpeedMeasure(void *pvParameters) {
    (void) pvParameters;

    unsigned long lastPulseCount = 0;
    TickType_t lastWakeTime = xTaskGetTickCount();
    const TickType_t measureInterval = pdMS_TO_TICKS(100);
    const double filterAlpha = 0.3;

    for (;;) {
        // Atomically snapshot the volatile ISR counter
        noInterrupts();
        unsigned long currentPulses = pulseCount;
        interrupts();

        unsigned long deltaPulses = currentPulses - lastPulseCount;
        lastPulseCount = currentPulses;

        // Convert pulse delta to RPM and apply exponential moving average
        double rawRPM = (deltaPulses * 60000.0) / (SLOTS_PER_REVOLUTION * 100.0);
        smoothedRPM = (filterAlpha * rawRPM) + ((1.0 - filterAlpha) * smoothedRPM);

        if (xSemaphoreTake(xDataMutex, portMAX_DELAY) == pdTRUE) {
            measuredRPM = smoothedRPM;
            xSemaphoreGive(xDataMutex);
        }

        vTaskDelayUntil(&lastWakeTime, measureInterval);
    }
}

// Task 2: Compute PID output and apply slew-rate-limited PWM to the driver
void TaskSpeedControl(void *pvParameters) {
    (void) pvParameters;
    double lastPWM = 0;

    TickType_t lastWakeTime = xTaskGetTickCount();
    const TickType_t controlInterval = pdMS_TO_TICKS(50);

    for (;;) {
        double currentRPM, targetRPM;
        if (xSemaphoreTake(xDataMutex, portMAX_DELAY) == pdTRUE) {
            currentRPM = measuredRPM;
            targetRPM = desiredRPM;
            xSemaphoreGive(xDataMutex);
        }

        measuredRPM = currentRPM;
        desiredRPM = targetRPM;
        motorPID.Compute();

        // Enforce stop condition and minimum PWM floor to avoid stalling
        double finalPWM;
        if (targetRPM == 0) {
            finalPWM = 0;
        } else if (pwmOutput < MIN_PWM) {
            finalPWM = MIN_PWM;
        } else {
            finalPWM = pwmOutput;
        }

        // Cap PWM step size per cycle for smoother acceleration/deceleration
        double maxChange = 10.0;
        if (finalPWM > lastPWM + maxChange) {
            finalPWM = lastPWM + maxChange;
        } else if (finalPWM < lastPWM - maxChange) {
            finalPWM = lastPWM - maxChange;
        }
        lastPWM = finalPWM;

        analogWrite(PIN_PWMA, (int)finalPWM);

        if (xSemaphoreTake(xDataMutex, portMAX_DELAY) == pdTRUE) {
            pwmOutput = finalPWM;
            xSemaphoreGive(xDataMutex);
        }

        vTaskDelayUntil(&lastWakeTime, controlInterval);
    }
}

// Task 3: Poll Serial Monitor for updated target RPM setpoints
void TaskUserInput(void *pvParameters) {
    (void) pvParameters;

    for (;;) {
        if (Serial.available() > 0) {
            double newSpeed = Serial.parseFloat();

            // Flush any trailing characters/newlines
            while (Serial.available()) {
                Serial.read();
            }

            if (newSpeed >= 0 && newSpeed <= MAX_RPM) {
                if (xSemaphoreTake(xDataMutex, portMAX_DELAY) == pdTRUE) {
                    desiredRPM = newSpeed;
                    xSemaphoreGive(xDataMutex);
                }
                Serial.print(F(">> New target: "));
                Serial.print(newSpeed, 0);
                Serial.println(F(" RPM"));
            } else {
                Serial.println(F(">> Invalid! Enter 0-1000"));
            }
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

// Task 4: Refresh 16x2 LCD and log live telemetry to Serial every 500 ms
void TaskDisplay(void *pvParameters) {
    (void) pvParameters;

    TickType_t lastWakeTime = xTaskGetTickCount();
    const TickType_t displayInterval = pdMS_TO_TICKS(500);

    for (;;) {
        double currentRPM, targetRPM, currentPWM;
        if (xSemaphoreTake(xDataMutex, portMAX_DELAY) == pdTRUE) {
            currentRPM = measuredRPM;
            targetRPM = desiredRPM;
            currentPWM = pwmOutput;
            xSemaphoreGive(xDataMutex);
        }

        // Print status to Serial Monitor
        Serial.print(F("Desired: "));
        Serial.print(targetRPM, 0);
        Serial.print(F(" RPM | Measured: "));
        Serial.print(currentRPM, 0);
        Serial.print(F(" RPM | PWM: "));
        Serial.println(currentPWM, 0);

        // Update 16x2 LCD (trailing spaces overwrite leftover digits)
        lcd.setCursor(0, 0);
        lcd.print("Des:");
        lcd.print((int)targetRPM);
        lcd.print(" RPM    ");

        lcd.setCursor(0, 1);
        lcd.print("Cur:");
        lcd.print((int)currentRPM);
        lcd.print(" RPM    ");

        vTaskDelayUntil(&lastWakeTime, displayInterval);
    }
}
