#include <Arduino.h>
#include "FixedPID.h"

FixedPID pid;

constexpr uint32_t SAMPLE_HZ = 1000;
constexpr uint32_t SAMPLE_PERIOD_US = 1000000UL / SAMPLE_HZ;
uint32_t lastSampleUs = 0;

int32_t simulatedInput = 0;
uint32_t sample = 0;

void setup(){
    Serial.begin(115200);

    // Fixed-rate mode precomputes the time-dependent PID scaling.
    pid.setTunings(
        1500,   // Kp = 1.5
        200,    // Ki = 0.2
        50      // Kd = 0.05
    );

    pid.setOutputLimits(-10000, 10000);
    pid.setIntegralLimits(-3000, 3000);
    pid.setFrequency(SAMPLE_HZ);
    pid.setErrorDeadband(8);
    pid.setErrorIntegralThreshold(250);
    pid.setDerivativeFilter(250);
    lastSampleUs = micros();
}

void loop(){
    const uint32_t now = micros();
    if (now - lastSampleUs < SAMPLE_PERIOD_US) {
        return;
    }
    lastSampleUs += SAMPLE_PERIOD_US;
    // Skip missed ticks instead of running several updates back to back.
    if (now - lastSampleUs >= SAMPLE_PERIOD_US) {
        lastSampleUs = now;
    }

    int32_t target = 1000;

    // Add a small, deterministic sensor disturbance to show deadband and D filtering.
    int32_t noise = (int32_t)(sample % 7) - 3;
    int32_t measuredInput = simulatedInput + noise*3;
    int32_t output = pid.updateFixedRate(target, measuredInput);

    // A tiny first-order plant model: the output changes the measured position.
    simulatedInput += output/500;

    if (sample % 25 == 0) {
        Serial.print("Target: ");
        Serial.print(target);
        Serial.print("  Input: ");
        Serial.print(measuredInput);
        Serial.print("  Output: ");
        Serial.println(output);
    }

    sample++;
}