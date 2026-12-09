// MotorController.cpp
#include "MotorController.h"

void MotorController::begin()
{
    const int pins[] = {AIN1, AIN2, BIN1, BIN2};

    for (int pin : pins) {
        pinMode(pin, OUTPUT);
        analogWriteFrequency(pin, PWM_FREQ);
        analogWriteResolution(pin, PWM_RESOLUTION);
    }

    setMotor(LEFT, 0);
    setMotor(RIGHT, 0);
}

void MotorController::setMotor(MotorType motor, int speed)
{
    int pin1 = (motor == RIGHT) ? AIN1 : BIN1;
    int pin2 = (motor == RIGHT) ? AIN2 : BIN2;

    speed = constrain(speed, -255, 255);

    if (motor == LEFT) lastLeftPWM = speed;
    else               lastRightPWM = speed;

    analogWrite(pin1, speed > 0 ? speed : 0);
    analogWrite(pin2, speed < 0 ? -speed : 0);
}

// Kompensasi motor kanan terhadap motor kiri
int MotorController::calculateRightPWM(int a)
{
    // return constrain((int)roundf(0.8654f * a + 8.066f), 0, 255);
    return a;
}

// pwm bertanda: dipakai oleh LQR. |pwm| <= 100 dianggap deadzone.
void MotorController::setWalkSigned(int pwm)
{
    pwm = constrain(pwm, -255, 255);

    if (abs(pwm) <= 100) {
        setMotor(LEFT, 0);
        setMotor(RIGHT, 0);
        return;
    }

    int direction = (pwm > 0) ? 1 : -1;
    int magnitude = abs(pwm);

    setMotor(LEFT, direction * magnitude);
    setMotor(RIGHT, direction * calculateRightPWM(magnitude));
}