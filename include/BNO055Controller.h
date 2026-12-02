
#ifndef BNO055_CONTROLLER_H
#define BNO055_CONTROLLER_H

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>

class BNO055Controller {
public:
    BNO055Controller();

    bool begin();
    bool update();

    float getPitch() const;
    uint32_t getInterval() const;

private:
    static constexpr uint8_t BNO055_ADDR = 0x28;
    static constexpr uint8_t BNO055_PITCH_REG = 0x1E;
    static constexpr uint32_t BNO055_INTERVAL_US = 10000;

    Adafruit_BNO055 bno;

    float pitch = 0.0f;
    uint32_t lastBNORead = 0;
    uint32_t interval = 0;

    bool readPitch(float &pitchValue);
};

#endif
