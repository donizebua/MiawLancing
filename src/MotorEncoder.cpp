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

MotorEncoder::MotorEncoder()
{
}

void MotorEncoder::begin()
{
    instance = this;

    pinMode(ENCODER_A_RIGHT, INPUT_PULLUP);
    pinMode(ENCODER_B_RIGHT, INPUT_PULLUP);

    // GPIO 34 dan 35 tidak punya internal pull-up
    pinMode(ENCODER_A_LEFT, INPUT);
    pinMode(ENCODER_B_LEFT, INPUT);

    attachInterrupt(digitalPinToInterrupt(ENCODER_A_RIGHT), rightEncoderISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(ENCODER_A_LEFT), leftEncoderISR, CHANGE);
}

void IRAM_ATTR MotorEncoder::rightEncoderISR()
{
    MotorEncoder* o = instance;
    int step = (digitalRead(ENCODER_A_RIGHT) == digitalRead(ENCODER_B_RIGHT)) ? 1 : -1;

    portENTER_CRITICAL_ISR(&o->encoderMux);
    o->rightCount += step;
    portEXIT_CRITICAL_ISR(&o->encoderMux);
}

void IRAM_ATTR MotorEncoder::leftEncoderISR()
{
    MotorEncoder* o = instance;
    int step = (digitalRead(ENCODER_A_LEFT) == digitalRead(ENCODER_B_LEFT)) ? 1 : -1;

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