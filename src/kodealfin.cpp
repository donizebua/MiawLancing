
#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <esp_timer.h>

// ============================================================
// TWABR - ESP32 + DRV8833 + BNO055
// Adaptasi struktur kontrol teman, menggunakan model LQR 4-state.
// ============================================================

// -------------------- KONFIGURASI PIN -----------------------

constexpr int MOTOR_DEADZONE = 130;

// DRV8833
constexpr uint8_t LEFT_IN1  = 14;
constexpr uint8_t LEFT_IN2  = 27;
constexpr uint8_t RIGHT_IN1 = 26;
constexpr uint8_t RIGHT_IN2 = 25;

// Encoder
constexpr uint8_t RIGHT_ENC_A = 33;
constexpr uint8_t RIGHT_ENC_B = 32;
constexpr uint8_t LEFT_ENC_A  = 34;
constexpr uint8_t LEFT_ENC_B  = 35;

// BNO055
constexpr uint8_t SDA_PIN = 21;
constexpr uint8_t SCL_PIN = 22;
constexpr uint8_t BNO_ADDRESS = 0x28;

// -------------------- PARAMETER KONTROL ---------------------

constexpr uint32_t CONTROL_PERIOD_US = 5000; // 200 Hz

constexpr float WHEEL_RADIUS = 0.03325f;
constexpr float ENCODER_CPR = 450.0f;

constexpr int WHEEL_SPEED_WINDOW = 16;

constexpr int BALANCE_MAX_PWM = 45;
constexpr int PWM_CHANGE_PER_SAMPLE = 15;

constexpr float TORQUE_PER_PWM = 0.00031f;

// LQR robotmu: state [x, velocity, pitch, pitch_rate]
constexpr float K1 = -0.0397f;
constexpr float K2 = -0.0543f;
constexpr float K3 = -0.4577f;
constexpr float K4 = -0.0365f;

// Tanda arah encoder dan motor.
// Jika arah pembacaan atau respons motor terbalik, ubah tanda ini.
constexpr int LEFT_ENCODER_SIGN = -1;
constexpr int RIGHT_ENCODER_SIGN = 1;

constexpr int LEFT_MOTOR_SIGN = 1;
constexpr int RIGHT_MOTOR_SIGN = 1;

// Sesuaikan jika arah gyro BNO055 terbalik.
constexpr float PITCH_SIGN = 1.0f;
constexpr float GYRO_SIGN = 1.0f;

// Batas keselamatan
constexpr float MAX_MEASURED_TILT = 20.0f * DEG_TO_RAD;
constexpr float MAX_ESTIMATED_TILT = 12.0f * DEG_TO_RAD;
constexpr int MAX_TILT_SAMPLES = 4;

// Kalibrasi 2 detik
constexpr int CALIBRATION_SAMPLES =
    2000000UL / CONTROL_PERIOD_US;

// ============================================================
// VARIABEL GLOBAL
// ============================================================

enum class Mode : uint8_t {
    IDLE,
    CALIBRATING,
    BALANCE
};

Mode mode = Mode::IDLE;

portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;

volatile int32_t leftCount = 0;
volatile int32_t rightCount = 0;

uint32_t nextSampleUs = 0;
uint32_t sampleIndex = 0;

int balancePWM = 0;
int largeTiltSamples = 0;

float appliedTorque = 0.0f;

// Data IMU
float measuredAngle = 0.0f;
float measuredRate = 0.0f;

float angleZero = 0.0f;
float gyroZero = 0.0f;

// State robot
float xPosition = 0.0f;
float wheelSpeed = 0.0f;
float angle = 0.0f;
float rate = 0.0f;

// Estimasi kecepatan roda
struct WheelCounts {
    int32_t left;
    int32_t right;
};

WheelCounts wheelHistory[WHEEL_SPEED_WINDOW];
float rateHistory[WHEEL_SPEED_WINDOW];

int wheelHistoryIndex = 0;
float wheelRateSum = 0.0f;

// Kalibrasi
float angleSum = 0.0f;
float rateSum = 0.0f;
float angleSquareSum = 0.0f;
float rateSquareSum = 0.0f;

int calibrationSamples = 0;

// Encoder
int32_t initialLeftCount = 0;
int32_t initialRightCount = 0;

// ============================================================
// FUNGSI ENCODER
// ============================================================

void ARDUINO_ISR_ATTR countRightEdge()
{
    int32_t step =
        (digitalRead(RIGHT_ENC_A) == digitalRead(RIGHT_ENC_B))
        ? 1 : -1;

    portENTER_CRITICAL_ISR(&encoderMux);
    rightCount += step;
    portEXIT_CRITICAL_ISR(&encoderMux);
}

void ARDUINO_ISR_ATTR countLeftEdge()
{
    int32_t step =
        (digitalRead(LEFT_ENC_A) == digitalRead(LEFT_ENC_B))
        ? -1 : 1;

    portENTER_CRITICAL_ISR(&encoderMux);
    leftCount += step;
    portEXIT_CRITICAL_ISR(&encoderMux);
}

WheelCounts readWheelCounts()
{
    WheelCounts counts;

    portENTER_CRITICAL(&encoderMux);
    counts.left = leftCount;
    counts.right = rightCount;
    portEXIT_CRITICAL(&encoderMux);

    return counts;
}

// ============================================================
// FUNGSI BNO055
// ============================================================

bool readBNORegisters(uint8_t reg, uint8_t* data, size_t length)
{
    Wire.beginTransmission(BNO_ADDRESS);
    Wire.write(reg);

    if (Wire.endTransmission(false) != 0) {
        return false;
    }

    size_t received = Wire.requestFrom(
        (uint8_t)BNO_ADDRESS,
        (uint8_t)length
    );

    if (received != length) {
        while (Wire.available()) Wire.read();
        return false;
    }

    for (size_t i = 0; i < length; i++) {
        data[i] = Wire.read();
    }

    return true;
}

bool writeBNORegister(uint8_t reg, uint8_t value)
{
    Wire.beginTransmission(BNO_ADDRESS);
    Wire.write(reg);
    Wire.write(value);

    return Wire.endTransmission() == 0;
}

int16_t readSignedWord(const uint8_t* data)
{
    return (int16_t)(
        ((uint16_t)data[1] << 8) |
        data[0]
    );
}

bool startBNO055()
{
    uint8_t chipID = 0;

    if (!readBNORegisters(0x00, &chipID, 1)) {
        return false;
    }

    if (chipID != 0xA0) {
        return false;
    }

    // CONFIGMODE
    if (!writeBNORegister(0x3D, 0x00)) {
        return false;
    }

    delay(25);

    // PAGE 0
    writeBNORegister(0x07, 0x00);

    // IMUPLUS mode: accelerometer + gyroscope fusion
    if (!writeBNORegister(0x3D, 0x08)) {
        return false;
    }

    delay(100);

    return true;
}

bool readBNO055(float& pitch, float& gyro)
{
    uint8_t pitchData[2];
    uint8_t gyroData[2];

    // Euler pitch: register 0x1E
    if (!readBNORegisters(0x1E, pitchData, 2)) {
        return false;
    }

    // Gyroscope Y: register 0x16
    if (!readBNORegisters(0x16, gyroData, 2)) {
        return false;
    }

    int16_t rawPitch = readSignedWord(pitchData);
    int16_t rawGyro = readSignedWord(gyroData);

    // BNO055 Euler unit = 1/16 degree
    float pitchDeg = rawPitch / 16.0f;

    // Mengikuti konvensi kode lamamu:
    // posisi tegak berada di sekitar 180 derajat.
    pitch = PITCH_SIGN *
        (pitchDeg - 180.0f) * DEG_TO_RAD;

    // Gyroscope BNO055 = 16 LSB per degree/second
    gyro = GYRO_SIGN *
        (rawGyro / 16.0f) * DEG_TO_RAD;

    // Normalisasi sudut ke -PI ... PI
    while (pitch > PI) pitch -= 2.0f * PI;
    while (pitch < -PI) pitch += 2.0f * PI;

    return true;
}

// ============================================================
// MOTOR DRV8833
// ============================================================

bool motorReady = false;

void writeMotor(
    uint8_t in1,
    uint8_t in2,
    int pwm,
    int motorSign
) {
    pwm *= motorSign;

    // Scaling -45..45 menjadi -255..255
    int outputPWM = map(
        constrain(pwm, -BALANCE_MAX_PWM, BALANCE_MAX_PWM),
        -BALANCE_MAX_PWM,
        BALANCE_MAX_PWM,
        -255,
        255
    );

    if (outputPWM > 0) {
        ledcWrite(in2, 0);
        ledcWrite(in1, outputPWM);
    }
    else if (outputPWM < 0) {
        ledcWrite(in1, 0);
        ledcWrite(in2, -outputPWM);
    }
    else {
        ledcWrite(in1, 0);
        ledcWrite(in2, 0);
    }
}

void setMotors(int left, int right)
{
    writeMotor(
        LEFT_IN1,
        LEFT_IN2,
        left,
        LEFT_MOTOR_SIGN
    );

    writeMotor(
        RIGHT_IN1,
        RIGHT_IN2,
        right,
        RIGHT_MOTOR_SIGN
    );
}

void stopMotors()
{
    setMotors(0, 0);

    balancePWM = 0;
    appliedTorque = 0.0f;

    wheelSpeed = 0.0f;
    xPosition = 0.0f;

    wheelRateSum = 0.0f;
    largeTiltSamples = 0;

    mode = Mode::IDLE;
}

// ============================================================
// KALIBRASI
// ============================================================

void resetCalibration()
{
    calibrationSamples = 0;

    angleSum = 0.0f;
    rateSum = 0.0f;

    angleSquareSum = 0.0f;
    rateSquareSum = 0.0f;
}

void startCalibration()
{
    stopMotors();
    resetCalibration();

    mode = Mode::CALIBRATING;

    Serial.println("# Calibration started.");
    Serial.println("# Hold robot upright and still.");
}

void startBalance()
{
    angle = measuredAngle - angleZero;
    rate = measuredRate - gyroZero;

    WheelCounts counts = readWheelCounts();

    initialLeftCount = counts.left;
    initialRightCount = counts.right;

    for (int i = 0; i < WHEEL_SPEED_WINDOW; i++) {
        wheelHistory[i] = counts;
        rateHistory[i] = 0.0f;
    }

    wheelHistoryIndex = 0;
    wheelRateSum = 0.0f;

    wheelSpeed = 0.0f;
    xPosition = 0.0f;

    balancePWM = 0;
    appliedTorque = 0.0f;

    largeTiltSamples = 0;

    mode = Mode::BALANCE;

    Serial.println("# Balance mode started.");
}

void updateCalibration()
{
    angleSum += measuredAngle;
    rateSum += measuredRate;

    angleSquareSum += measuredAngle * measuredAngle;
    rateSquareSum += measuredRate * measuredRate;

    calibrationSamples++;

    if (calibrationSamples < CALIBRATION_SAMPLES) {
        return;
    }

    angleZero = angleSum / calibrationSamples;
    gyroZero = rateSum / calibrationSamples;

    float angleVariance =
        angleSquareSum / calibrationSamples -
        angleZero * angleZero;

    float rateVariance =
        rateSquareSum / calibrationSamples -
        gyroZero * gyroZero;

    float maxVariation = 1.0f * DEG_TO_RAD;

    bool stable =
        angleVariance < maxVariation * maxVariation &&
        rateVariance < maxVariation * maxVariation;

    bool upright =
        fabsf(angleZero) < 12.0f * DEG_TO_RAD &&
        fabsf(measuredAngle - angleZero) <= 5.0f * DEG_TO_RAD &&
        fabsf(measuredRate - gyroZero) <= 10.0f * DEG_TO_RAD;

    if (!stable || !upright) {
        stopMotors();

        Serial.println(
            "# Calibration rejected: hold robot upright and still."
        );

        return;
    }

    startBalance();
}

// ============================================================
// ESTIMASI KECEPATAN RODA
// ============================================================

void updateWheelSpeed()
{
    constexpr float windowSeconds =
        WHEEL_SPEED_WINDOW * CONTROL_PERIOD_US * 1.0e-6f;

    WheelCounts counts = readWheelCounts();

    WheelCounts previous = wheelHistory[wheelHistoryIndex];

    float leftTurns =
        (counts.left - previous.left) *
        LEFT_ENCODER_SIGN / ENCODER_CPR;

    float rightTurns =
        (counts.right - previous.right) *
        RIGHT_ENCODER_SIGN / ENCODER_CPR;

    float relativeSpeed =
        (leftTurns + rightTurns) *
        (PI * WHEEL_RADIUS) /
        windowSeconds;

    // Kompensasi rotasi roda relatif terhadap chassis.
    wheelSpeed =
        relativeSpeed +
        WHEEL_RADIUS *
        wheelRateSum / WHEEL_SPEED_WINDOW;

    wheelRateSum +=
        rate - rateHistory[wheelHistoryIndex];

    wheelHistory[wheelHistoryIndex] = counts;
    rateHistory[wheelHistoryIndex] = rate;

    wheelHistoryIndex =
        (wheelHistoryIndex + 1) % WHEEL_SPEED_WINDOW;

    // Integrasi posisi robot
    xPosition += wheelSpeed *
        (CONTROL_PERIOD_US * 1.0e-6f);
}

// ============================================================
// LQR DAN KONVERSI TORSI KE PWM
// ============================================================

int torqueToPWM(float torque)
{
    float pwm = torque / TORQUE_PER_PWM;

    pwm = constrain(
        pwm,
        -static_cast<float>(BALANCE_MAX_PWM),
        static_cast<float>(BALANCE_MAX_PWM)
    );

    int target = lroundf(pwm);

    // Slew-rate limiter
    balancePWM += constrain(
        target - balancePWM,
        -PWM_CHANGE_PER_SAMPLE,
        PWM_CHANGE_PER_SAMPLE
    );

    appliedTorque = balancePWM * TORQUE_PER_PWM;

    return balancePWM;
}

void updateControl()
{
    updateWheelSpeed();

    // LQR state:
    // xPosition : posisi robot (m)
    // wheelSpeed: kecepatan robot (m/s)
    // angle     : sudut pitch (rad)
    // rate      : kecepatan sudut pitch (rad/s)

    float torqueRequest = -(
        K1 * xPosition +
        K2 * wheelSpeed +
        K3 * angle +
        K4 * rate
    );

    int pwm = torqueToPWM(torqueRequest);

    // Kedua motor menerima perintah yang sama.
    setMotors(pwm, pwm);
}

// ============================================================
// SAFETY
// ============================================================

void checkSafety()
{
    if (fabsf(measuredAngle - angleZero) > MAX_MEASURED_TILT) {
        largeTiltSamples++;
    }
    else {
        largeTiltSamples = 0;
    }

    if (
        largeTiltSamples >= MAX_TILT_SAMPLES ||
        fabsf(angle) > MAX_ESTIMATED_TILT
    ) {
        Serial.println("# STOP: tilt limit.");
        stopMotors();
    }
}

// ============================================================
// SERIAL COMMAND
// ============================================================

void processSerial()
{
    static String command = "";

    while (Serial.available()) {
        char c = Serial.read();

        if (c == '\n' || c == '\r') {
            command.trim();
            command.toUpperCase();

            if (command == "ON") {
                if (mode == Mode::IDLE) {
                    startCalibration();
                }
            }
            else if (command == "OFF") {
                stopMotors();
                Serial.println("# Motors stopped.");
            }
            else if (command == "HELP") {
                Serial.println("# Commands: ON, OFF, HELP");
            }

            command = "";
        }
        else if (command.length() < 20) {
            command += c;
        }
    }
}

// ============================================================
// TELEMETRI
// ============================================================

void reportData()
{
    Serial.print(micros());
    Serial.print(',');

    Serial.print(measuredAngle * RAD_TO_DEG, 3);
    Serial.print(',');

    Serial.print(measuredRate * RAD_TO_DEG, 3);
    Serial.print(',');

    Serial.print(angle * RAD_TO_DEG, 3);
    Serial.print(',');

    Serial.print(rate * RAD_TO_DEG, 3);
    Serial.print(',');

    Serial.print(xPosition, 4);
    Serial.print(',');

    Serial.print(wheelSpeed, 4);
    Serial.print(',');

    Serial.print((int)mode);
    Serial.print(',');

    Serial.print(balancePWM);
    Serial.print(',');

    Serial.println(appliedTorque, 5);
}

// ============================================================
// SETUP
// ============================================================

void setup()
{
    Serial.begin(115200);

    // Motor pins
    pinMode(LEFT_IN1, OUTPUT);
    pinMode(LEFT_IN2, OUTPUT);
    pinMode(RIGHT_IN1, OUTPUT);
    pinMode(RIGHT_IN2, OUTPUT);

    motorReady =
        ledcAttach(LEFT_IN1, 20000, 8) &&
        ledcAttach(LEFT_IN2, 20000, 8) &&
        ledcAttach(RIGHT_IN1, 20000, 8) &&
        ledcAttach(RIGHT_IN2, 20000, 8);

    setMotors(0, 0);

    if (!motorReady) {
        Serial.println("# Motor initialization failed.");
        while (true) {
            delay(1000);
        }
    }

    // Encoder pins
    pinMode(RIGHT_ENC_A, INPUT_PULLUP);
    pinMode(RIGHT_ENC_B, INPUT_PULLUP);

    // GPIO34 dan GPIO35 tidak memiliki internal pull-up.
    pinMode(LEFT_ENC_A, INPUT);
    pinMode(LEFT_ENC_B, INPUT);

    attachInterrupt(
        digitalPinToInterrupt(RIGHT_ENC_A),
        countRightEdge,
        CHANGE
    );

    attachInterrupt(
        digitalPinToInterrupt(LEFT_ENC_A),
        countLeftEdge,
        CHANGE
    );

    // BNO055
    Wire.begin(SDA_PIN, SCL_PIN, 400000);
    Wire.setTimeOut(3);

    if (!startBNO055()) {
        Serial.println("# BNO055 initialization failed.");

        while (true) {
            setMotors(0, 0);
            delay(1000);
        }
    }

    Serial.println("# BNO055 initialized.");
    Serial.println("# Commands: ON / OFF / HELP");

    Serial.println(
        "time_us,pitch_raw,gyro_raw,pitch,rate,"
        "position,velocity,mode,pwm,torque"
    );

    nextSampleUs = micros() + CONTROL_PERIOD_US;
}

// ============================================================
// MAIN LOOP
// ============================================================

void loop()
{
    processSerial();

    uint32_t now = micros();

    int32_t late =
        static_cast<int32_t>(now - nextSampleUs);

    if (late < 0) {
        return;
    }

    // Jadwal sampling tetap 5 ms.
    nextSampleUs +=
        (static_cast<uint32_t>(late) / CONTROL_PERIOD_US + 1) *
        CONTROL_PERIOD_US;

    // Baca IMU
    if (!readBNO055(measuredAngle, measuredRate)) {
        if (mode != Mode::IDLE) {
            Serial.println("# STOP: BNO055 read failed.");
        }

        stopMotors();
        return;
    }

    // Update state IMU pada semua mode
    angle = measuredAngle - angleZero;
    rate  = measuredRate - gyroZero;

    if (mode == Mode::CALIBRATING) {
        updateCalibration();
    }
    else if (mode == Mode::BALANCE) {

        // Jangan lanjutkan kontrol jika loop terlambat.
        if (late >= 1000) {
            Serial.println("# STOP: control deadline missed.");
            stopMotors();
            return;
        }

        checkSafety();

        if (mode == Mode::BALANCE) {
            updateControl();
        }
    }

    if (++sampleIndex % 2 == 0) {
        reportData();
    }
}
