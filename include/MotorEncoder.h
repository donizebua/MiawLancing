// MotorEncoder.h

#ifndef MOTOR_ENCODER_H
#define MOTOR_ENCODER_H

#include <Arduino.h>

#define ENCODER_A_RIGHT 33
#define ENCODER_B_RIGHT 32
#define ENCODER_A_LEFT  34
#define ENCODER_B_LEFT  35

class MotorEncoder {
public:
    MotorEncoder();

    void begin();

    long getRightCount();
    long getLeftCount();
    float getRightRPM();
    float getLeftRPM();

private:

    volatile long rightCount = 0;
    volatile long leftCount = 0;

    portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;

    static MotorEncoder* instance;

    static void IRAM_ATTR rightEncoderISR();
    static void IRAM_ATTR leftEncoderISR();
};

#endif