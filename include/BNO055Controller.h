// BNO055Controller.h
#ifndef BNO055_CONTROLLER_H
#define BNO055_CONTROLLER_H

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_BNO055.h>

class BNO055Controller {
public:
    BNO055Controller();

    bool begin();
    bool readPitch(float &pitchValue);   // derajat, dipanggil oleh taskBNO055

private:
    static constexpr uint8_t BNO055_ADDR = 0x28;
    static constexpr uint8_t BNO055_PITCH_REG = 0x1E;

    Adafruit_BNO055 bno;
};

#endif