
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>

// Motor B
#define BIN1 14
#define BIN2 27

// Motor A
#define AIN1 26
#define AIN2 25

#define PWM_FREQ 20000
#define PWM_RESOLUTION 8

enum motorType {LEFT, RIGHT};

// BNO055
#define BNO055_ADDR 0x28
#define BNO055_INTERVAL_US 10000  // 100 Hz

#define BNO055_PITCH_REG 0x1E

Adafruit_BNO055 bno(55, BNO055_ADDR, &Wire);

float pitch = 0.0f;

uint32_t lastBNORead = 0;


void setMotor(motorType motor, int speed)
{
    int pin1;
    int pin2;

    if (motor == LEFT) {
        pin1 = AIN1;
        pin2 = AIN2;
    }
    else if (motor == RIGHT) {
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

void processCommand(String cmd)
{
    cmd.trim();
    cmd.toUpperCase();

    if (cmd == "HELP") {
        Serial.println("Available commands:");
        Serial.println("L220  : Motor LEFT, PWM +220");
        Serial.println("L-100 : Motor LEFT, PWM -100");
        Serial.println("R220  : Motor RIGHT, PWM +220");
        Serial.println("R-100 : Motor RIGHT, PWM -100");
        Serial.println("L0 / R0 : Stop motor");
        Serial.println("HELP  : Show commands");
        return;
    }

    if (cmd.length() < 2) {
        Serial.println("Invalid command");
        return;
    }

    char motor = cmd[0];

    if (motor != 'L' && motor != 'R') {
        Serial.println("Unknown motor. Use L or R.");
        return;
    }

        String value = cmd.substring(1);

        // Allow optional negative sign
        int startIndex = (value[0] == '-') ? 1 : 0;

        if (value.length() == startIndex) {
            Serial.println("Invalid PWM value");
            return;
        }

        for (unsigned int i = startIndex; i < value.length(); i++) {
            if (!isDigit(value[i])) {
                Serial.println("Invalid PWM value");
                return;
            }
        }

    int pwm = value.toInt();

    if (pwm < -255 || pwm > 255) {
        Serial.println("PWM range: -255 to 255");
        return;
    }

    if (motor == 'L') {
        setMotor(LEFT, pwm);
    }
    else {
        setMotor(RIGHT, pwm);
    }

    Serial.print("Motor ");
    Serial.print(motor);
    Serial.print(" set to PWM: ");
    Serial.println(pwm);
}

bool initBNO055()
{
    Wire.begin();
    Wire.setClock(400000);  // I2C 400 kHz

    // IMUPLUS: Accelerometer + Gyroscope
    if (!bno.begin(OPERATION_MODE_IMUPLUS)) {
        return false;
    }

    bno.setExtCrystalUse(true);

    return true;
}

bool readBNO055Pitch(float &pitchValue)
{
    // Pilih register pitch
    Wire.beginTransmission(BNO055_ADDR);
    Wire.write(BNO055_PITCH_REG);

    if (Wire.endTransmission(false) != 0) {
        return false;
    }

    // Baca hanya 2 byte
    if (Wire.requestFrom((uint8_t)BNO055_ADDR, (uint8_t)2) != 2) {
        return false;
    }

    uint8_t lsb = Wire.read();
    uint8_t msb = Wire.read();

    // Gabungkan menjadi signed 16-bit
    int16_t raw = (int16_t)((msb << 8) | lsb);

    // Resolusi BNO055: 1 derajat = 16 LSB
    pitchValue = raw / 16.0f;

    return true;
}

void updateBNO055()
{
    uint32_t now = micros();

    if ((uint32_t)(now - lastBNORead) < BNO055_INTERVAL_US) {
        return;
    }

    float newPitch = 0.0f;

    if (readBNO055Pitch(newPitch)) {
        pitch = newPitch;
    }

    uint32_t interval = now - lastBNORead;

    Serial.print("Interval = ");
    Serial.println(interval);

    Serial.print("Pitch = ");
    Serial.println(pitch);

    lastBNORead = now;
}

void setup()
{
    Serial.begin(115200);

    if (!initBNO055()) {
        Serial.println("BNO055 tidak terdeteksi!");
        while (true);
    }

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

    Serial.println("TWABR Ready!");
    Serial.println("Type HELP for commands.");
}

void loop()
{
    updateBNO055();

    if (Serial.available()) {
        String cmd = Serial.readStringUntil('\n');
        processCommand(cmd);
    }

}
