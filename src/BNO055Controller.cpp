
#include "BNO055Controller.h"

BNO055Controller::BNO055Controller()
    : bno(55, BNO055_ADDR, &Wire)
{
}

bool BNO055Controller::begin()
{
    Wire.begin();
    Wire.setClock(400000);

    if (!bno.begin(OPERATION_MODE_IMUPLUS)) {
        return false;
    }

    bno.setExtCrystalUse(true);

    return true;
}

bool BNO055Controller::readPitch(float &pitchValue)
{
    Wire.beginTransmission(BNO055_ADDR);
    Wire.write(BNO055_PITCH_REG);

    if (Wire.endTransmission(false) != 0) {
        return false;
    }

    if (Wire.requestFrom((uint8_t)BNO055_ADDR, (uint8_t)2) != 2) {
        return false;
    }

    uint8_t lsb = Wire.read();
    uint8_t msb = Wire.read();

    int16_t raw = (int16_t)((msb << 8) | lsb);

    pitchValue = raw / 16.0f;

    return true;
}

bool BNO055Controller::update()
{
    uint32_t now = micros();

    if ((uint32_t)(now - lastBNORead) >= BNO055_INTERVAL_US) {

        interval = now - lastBNORead;

        float newPitch;

        if (readPitch(newPitch)) {
            pitch = newPitch;
        }

        lastBNORead = now;

        return true;
    }

    return false;
}

float BNO055Controller::getPitch() const
{
    return pitch;
}

uint32_t BNO055Controller::getInterval() const
{
    return interval;
}
