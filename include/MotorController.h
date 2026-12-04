
#ifndef MOTOR_CONTROLLER_H
#define MOTOR_CONTROLLER_H
#include <Arduino.h>

enum MotorType {
    LEFT,
    RIGHT
};

class MotorController {
public:
    void begin();
    void setMotor(MotorType motor, int speed);

    void walk(int leftPWM);

    void setWalkSigned(int pwm);

private:
    static constexpr int BIN1 = 14;
    static constexpr int BIN2 = 27;
    static constexpr int AIN1 = 26;
    static constexpr int AIN2 = 25;

    static constexpr int PWM_FREQ = 20000;
    static constexpr int PWM_RESOLUTION = 8;

    int calculateRightPWM(int a);
};

#endif
