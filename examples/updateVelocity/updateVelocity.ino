#include <Arduino.h>
#include "FixedPID.h"

FixedPID pid;

constexpr uint32_t SAMPLE_HZ = 1000;
constexpr uint32_t SAMPLE_PERIOD_US = 1000000UL / SAMPLE_HZ;
uint32_t lastSampleUs = 0;

int32_t actuatorCommand = 0;
uint32_t sample = 0;

void setup(){
	Serial.begin(115200);

	// Velocity form updates the actuator command from changes in error.
    pid.setTunings(
        1500,   // Kp = 1.5
        200,    // Ki = 0.2
        50      // Kd = 0.05
    );

	pid.setOutputLimits(-10000, 10000);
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

	// This example treats actuatorCommand as a position-like actuator value.
	int32_t input = actuatorCommand/10;
	int32_t output = pid.updateVelocityFixedRate(target, input);
	actuatorCommand = output;

	if (sample % 25 == 0) {
		Serial.print("Target: ");
		Serial.print(target);
		Serial.print("  Input: ");
		Serial.print(input);
		Serial.print("  Actuator command: ");
		Serial.println(actuatorCommand);
	}

	// Reset the complete velocity-form state after a simulated restart.
	if (sample == 3000) {
		pid.reset();
		actuatorCommand = 0;
		Serial.println("Controller reset");
	}

	sample++;
}
