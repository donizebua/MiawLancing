// MotorEncoder.h

#ifndef MOTOR_ENCODER_H
#define MOTOR_ENCODER_H

#include <Arduino.h>

class MotorEncoder {
public:
    MotorEncoder(uint8_t A_r, uint8_t B_r,
                 uint8_t A_l, uint8_t B_l);

    void begin();

    long getRightCount();
    long getLeftCount();
    float getRightRPM();
    float getLeftRPM();

private:
    uint8_t A_r, B_r;
    uint8_t A_l, B_l;

    volatile long rightCount = 0;
    volatile long leftCount = 0;

    portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;

    static MotorEncoder* instance;

    static void IRAM_ATTR rightEncoderISR();
    static void IRAM_ATTR leftEncoderISR();
};

#endif