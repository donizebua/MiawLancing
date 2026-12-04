
#include "MotorController.h"

void MotorController::begin()
{
    pinMode(AIN1, OUTPUT);
    pinMode(AIN2, OUTPUT);
    pinMode(BIN1, OUTPUT);
    pinMode(BIN2, OUTPUT);

    analogWriteFrequency(AIN1, PWM_FREQ);
    analogWriteFrequency(AIN2, PWM_FREQ);
    analogWriteFrequency(BIN1, PWM_FREQ);
    analogWriteFrequency(BIN2, PWM_FREQ);

    analogWriteResolution(AIN1, PWM_RESOLUTION);
    analogWriteResolution(AIN2, PWM_RESOLUTION);
    analogWriteResolution(BIN1, PWM_RESOLUTION);
    analogWriteResolution(BIN2, PWM_RESOLUTION);

    setMotor(LEFT, 0);
    setMotor(RIGHT, 0);
}

void MotorController::setMotor(MotorType motor, int speed)
{
    int pin1;
    int pin2;

    if (motor == RIGHT) {
        pin1 = AIN1;
        pin2 = AIN2;
    }
    else if (motor == LEFT) {
        pin1 = BIN1;
        pin2 = BIN2;
    }
    else {
        return;
    }

    speed = constrain(speed, -255, 255);

    if (speed > 0) {
        analogWrite(pin1, speed);
        analogWrite(pin2, 0);
    }
    else if (speed < 0) {
        analogWrite(pin1, 0);
        analogWrite(pin2, -speed);
    }
    else {
        analogWrite(pin1, 0);
        analogWrite(pin2, 0);
    }
}

int MotorController::calculateRightPWM(int a)
{
    return constrain(
        (int)roundf(0.8654f * a + 8.066f),
        0,
        255
    );
}

void MotorController::walk(int leftPWM)
{
    leftPWM = constrain(leftPWM, 0, 255);

    int rightPWM = calculateRightPWM(leftPWM);

    setMotor(LEFT, leftPWM);
    setMotor(RIGHT, rightPWM);
}

void MotorController::setWalkSigned(int pwm)
{
    pwm = constrain(pwm, -255, 255);

    if (abs(pwm) <= 100) {
        setMotor(LEFT, 0);
        setMotor(RIGHT, 0);
        return;
    }

    int direction = (pwm >= 0) ? 1 : -1;
    int magnitude = abs(pwm);

    int rightPWM = calculateRightPWM(magnitude);

    setMotor(LEFT, direction * magnitude);
    setMotor(RIGHT, direction * rightPWM);
}