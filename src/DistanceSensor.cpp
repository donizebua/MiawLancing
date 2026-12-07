//DistanceSensor.cpp

#include "DistanceSensor.h"

DistanceSensor::DistanceSensor(
    uint8_t trigPin,
    uint8_t echoPin
) {
    this->trigPin = trigPin;
    this->echoPin = echoPin;
}

void DistanceSensor::begin()
{
    pinMode(trigPin, OUTPUT);
    pinMode(echoPin, INPUT);

    digitalWrite(trigPin, LOW);
}

float DistanceSensor::readDistance()
{
    digitalWrite(trigPin, LOW);
    delayMicroseconds(2);

    digitalWrite(trigPin, HIGH);
    delayMicroseconds(10);

    digitalWrite(trigPin, LOW);

    // Timeout 25 ms
    unsigned long duration = pulseIn(
        echoPin,
        HIGH,
        25000UL
    );

    if (duration == 0) {
        return -1.0f;
    }

    return duration * 0.0343f / 2.0f;
}