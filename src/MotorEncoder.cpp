
#include "MotorEncoder.h"

// Pointer menuju objek encoder
MotorEncoder* MotorEncoder::instance = nullptr;

MotorEncoder::MotorEncoder(
    uint8_t A_r, uint8_t B_r,
    uint8_t A_l, uint8_t B_l
) {
    this->A_r = A_r;
    this->B_r = B_r;
    this->A_l = A_l;
    this->B_l = B_l;
}

void MotorEncoder::begin()
{
    instance = this;

    pinMode(A_r, INPUT_PULLUP);
    pinMode(B_r, INPUT_PULLUP);

    // GPIO 34 dan 35 tidak memiliki internal pull-up
    pinMode(A_l, INPUT);
    pinMode(B_l, INPUT);

    attachInterrupt(
        digitalPinToInterrupt(A_r),
        rightEncoderISR,
        CHANGE
    );

    attachInterrupt(
        digitalPinToInterrupt(A_l),
        leftEncoderISR,
        CHANGE
    );
}

// ISR encoder kanan
void IRAM_ATTR MotorEncoder::rightEncoderISR()
{
    MotorEncoder* obj = instance;

    if (digitalRead(obj->A_r) == digitalRead(obj->B_r)) {
        portENTER_CRITICAL_ISR(&obj->encoderMux);
        obj->rightCount++;
        portEXIT_CRITICAL_ISR(&obj->encoderMux);
    } else {
        portENTER_CRITICAL_ISR(&obj->encoderMux);
        obj->rightCount--;
        portEXIT_CRITICAL_ISR(&obj->encoderMux);
    }
}

// ISR encoder kiri
void IRAM_ATTR MotorEncoder::leftEncoderISR()
{
    MotorEncoder* obj = instance;

    if (digitalRead(obj->A_l) == digitalRead(obj->B_l)) {
        portENTER_CRITICAL_ISR(&obj->encoderMux);
        obj->leftCount++;
        portEXIT_CRITICAL_ISR(&obj->encoderMux);
    } else {
        portENTER_CRITICAL_ISR(&obj->encoderMux);
        obj->leftCount--;
        portEXIT_CRITICAL_ISR(&obj->encoderMux);
    }
}

// Getter kanan
long MotorEncoder::getRightCount()
{
    long count;

    portENTER_CRITICAL(&encoderMux);
    count = rightCount;
    portEXIT_CRITICAL(&encoderMux);

    return count;
}

// Getter kiri
long MotorEncoder::getLeftCount()
{
    long count;

    portENTER_CRITICAL(&encoderMux);
    count = leftCount;
    portEXIT_CRITICAL(&encoderMux);

    return count;
}


float MotorEncoder::getRightRPM()
{
    static long lastCount = 0;
    static unsigned long lastTime = 0;

    unsigned long now = millis();

    long currentCount = getRightCount();

    float dt = (now - lastTime) / 1000.0f;

    if (dt <= 0) return 0;

    float rpm = ((currentCount - lastCount) / 1655.0f) * (60.0f / dt);

    lastCount = currentCount;
    lastTime = now;

    return rpm;
}

float MotorEncoder::getLeftRPM()
{
    static long lastCount = 0;
    static unsigned long lastTime = 0;

    unsigned long now = millis();

    long currentCount = getLeftCount();

    float dt = (now - lastTime) / 1000.0f;

    if (dt <= 0) return 0;

    float rpm = ((currentCount - lastCount) / 1655.0f) * (60.0f / dt);

    lastCount = currentCount;
    lastTime = now;

    return rpm;
}