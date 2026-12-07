// MotorEncoder.cpp
#include "MotorEncoder.h"

MotorEncoder* MotorEncoder::instance = nullptr;

namespace {

constexpr float ENC_COUNTS_PER_REV = 1655.0f;

struct RpmState {
    long lastCount = 0;
    unsigned long lastTime = 0;
};

RpmState rightState;
RpmState leftState;

float calcRPM(RpmState &s, long count)
{
    unsigned long now = millis();

    // Panggilan pertama hanya menyimpan titik awal
    if (s.lastTime == 0) {
        s.lastTime = now;
        s.lastCount = count;
        return 0.0f;
    }

    float dt = (now - s.lastTime) / 1000.0f;
    if (dt <= 0.0f) return 0.0f;

    float rpm = ((count - s.lastCount) / ENC_COUNTS_PER_REV) * (60.0f / dt);

    s.lastCount = count;
    s.lastTime = now;
    return rpm;
}

} // namespace

MotorEncoder::MotorEncoder(uint8_t A_r, uint8_t B_r, uint8_t A_l, uint8_t B_l)
    : A_r(A_r), B_r(B_r), A_l(A_l), B_l(B_l)
{
}

void MotorEncoder::begin()
{
    instance = this;

    pinMode(A_r, INPUT_PULLUP);
    pinMode(B_r, INPUT_PULLUP);

    // GPIO 34 dan 35 tidak punya internal pull-up
    pinMode(A_l, INPUT);
    pinMode(B_l, INPUT);

    attachInterrupt(digitalPinToInterrupt(A_r), rightEncoderISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(A_l), leftEncoderISR, CHANGE);
}

void IRAM_ATTR MotorEncoder::rightEncoderISR()
{
    MotorEncoder* o = instance;
    int step = (digitalRead(o->A_r) == digitalRead(o->B_r)) ? 1 : -1;

    portENTER_CRITICAL_ISR(&o->encoderMux);
    o->rightCount += step;
    portEXIT_CRITICAL_ISR(&o->encoderMux);
}

void IRAM_ATTR MotorEncoder::leftEncoderISR()
{
    MotorEncoder* o = instance;
    int step = (digitalRead(o->A_l) == digitalRead(o->B_l)) ? 1 : -1;

    portENTER_CRITICAL_ISR(&o->encoderMux);
    o->leftCount += step;
    portEXIT_CRITICAL_ISR(&o->encoderMux);
}

long MotorEncoder::getRightCount()
{
    portENTER_CRITICAL(&encoderMux);
    long c = rightCount;
    portEXIT_CRITICAL(&encoderMux);
    return c;
}

long MotorEncoder::getLeftCount()
{
    portENTER_CRITICAL(&encoderMux);
    long c = leftCount;
    portEXIT_CRITICAL(&encoderMux);
    return c;
}

float MotorEncoder::getRightRPM() { return calcRPM(rightState, getRightCount()); }
float MotorEncoder::getLeftRPM()  { return calcRPM(leftState, getLeftCount()); }