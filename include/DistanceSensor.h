// DistanceSensor.h

#pragma once

#include <Arduino.h>

class DistanceSensor {
public:
    DistanceSensor(uint8_t trigPin, uint8_t echoPin);

    void begin();
    float readDistance();

private:
    uint8_t trigPin;
    uint8_t echoPin;
};