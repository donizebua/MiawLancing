// twabr.cpp
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include <cstring>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>

#include "MotorController.h"
#include "BNO055Controller.h"
#include "CommandHandler.h"
#include "DisplayController.h"
#include "MotorEncoder.h"

// ============================================================
// KONFIGURASI
// ============================================================

#define ENCODER_A_RIGHT 33
#define ENCODER_B_RIGHT 32
#define ENCODER_A_LEFT  34
#define ENCODER_B_LEFT  35

// constexpr float K[4] = {
//     -0.11180999771559f,
//     -0.126618745203101f,
//     -0.651226906928065f,
//     -0.0451212280359275f
// };

// constexpr float K[4] = {
//     -0.113861670650f,
//     -0.115143521690f,
//     -0.558160996170f,
//     -0.041824150553f
// };

constexpr float K[4] = {
    -0.019276937318f,
    -0.032722244222f,
    -0.360385664434f,
    -0.025484799935f
};


constexpr float WHEEL_RADIUS    = 0.03325f;
constexpr float COUNTS_PER_REV  = 1655.0f;
constexpr float TORQUE_NOMINAL  = 0.0431492f;
constexpr float CONTROL_DT      = 0.01f;
constexpr float MAX_TILT_RAD    = 30.0f * DEG_TO_RAD;   // batas jatuh

// Isi sesuai jaringan Anda (jangan commit ke repo publik)
const char* WIFI_SSID     = "Al-Fatih";
const char* WIFI_PASSWORD = "Al-Fatih";
const unsigned int UDP_PORT = 4210;

// ============================================================
// OBJEK
// ============================================================

MotorController   motor;
BNO055Controller  bnoController;
CommandHandler    command(motor);
DisplayController displayController;
MotorEncoder      encoder(ENCODER_A_RIGHT, ENCODER_B_RIGHT,
                          ENCODER_A_LEFT,  ENCODER_B_LEFT);
WiFiUDP           udp;
bool              udpReady = false;

// ============================================================
// SHARED DATA
// ============================================================

volatile bool  balancingEnabled = true;   // diubah lewat perintah ON/OFF
volatile bool  global_pitch_ready = false;
volatile float global_pitch = 0.0f;
volatile float global_rpm_left = 0.0f;
volatile float global_rpm_right = 0.0f;
char global_ip[16] = "NO WIFI";

volatile float global_x = 0.0f;
volatile float global_v = 0.0f;
volatile float global_pitch_rate = 0.0f;
volatile float global_u = 0.0f;

portMUX_TYPE dataMux = portMUX_INITIALIZER_UNLOCKED;
SemaphoreHandle_t i2cMutex;   // BNO055 dan OLED berbagi bus I2C

// ============================================================
// HELPER
// ============================================================

float wrapAngle180(float angle)
{
    while (angle >= 180.0f) angle -= 360.0f;
    while (angle < -180.0f) angle += 360.0f;
    return angle;
}

int torqueToPWM(float torque)
{
    return (int)constrain((torque / TORQUE_NOMINAL) * 255.0f, -255.0f, 255.0f);
}

void showStatus(const char* msg)
{
    Serial.println(msg);

    DisplayData d;
    strncpy(d.ip, msg, sizeof(d.ip) - 1);
    displayController.update(d);
}

void publishLqrState(float x, float v, float pitchRate, float u)
{
    portENTER_CRITICAL(&dataMux);
    global_x = x;
    global_v = v;
    global_pitch_rate = pitchRate;
    global_u = u;
    portEXIT_CRITICAL(&dataMux);
}

// ============================================================
// TASK BNO055 | Core 0 | 100 Hz
// ============================================================

void taskBNO055(void *parameter)
{
    TickType_t lastWake = xTaskGetTickCount();

    while (true) {
        float pitch;
        bool ok = false;

        if (xSemaphoreTake(i2cMutex, portMAX_DELAY) == pdTRUE) {
            ok = bnoController.readPitch(pitch);
            xSemaphoreGive(i2cMutex);
        }

        if (ok) {
            portENTER_CRITICAL(&dataMux);
            global_pitch = pitch;
            global_pitch_ready = true;
            portEXIT_CRITICAL(&dataMux);
        }

        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(10));
    }
}

// ============================================================
// TASK OLED | Core 0 | 10 Hz
// ============================================================

void taskDisplay(void *parameter)
{
    TickType_t lastWake = xTaskGetTickCount();

    while (true) {
        DisplayData data;
        float rawPitch;

        portENTER_CRITICAL(&dataMux);
        rawPitch       = global_pitch;
        data.position  = global_x;
        data.velocity  = global_v;
        data.pitchRate = global_pitch_rate;
        data.u         = global_u;
        data.rpmLeft   = global_rpm_left;
        data.rpmRight  = global_rpm_right;
        strncpy(data.ip, global_ip, sizeof(data.ip) - 1);
        data.ip[sizeof(data.ip) - 1] = '\0';
        portEXIT_CRITICAL(&dataMux);

        data.pitch    = wrapAngle180(rawPitch - 180.0f);   // 0 = tegak
        data.pwmLeft  = motor.getLeftPWM();
        data.pwmRight = motor.getRightPWM();

        if (xSemaphoreTake(i2cMutex, portMAX_DELAY) == pdTRUE) {
            displayController.update(data);
            xSemaphoreGive(i2cMutex);
        }

        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(100));
    }
}

// ============================================================
// TASK LQR | Core 1 | 100 Hz
// u[k] = -K x[k], x = [posisi, kecepatan, pitch, pitchRate]
// ============================================================

void taskLQR(void *parameter)
{
    constexpr float DISTANCE_PER_COUNT =
        (2.0f * PI * WHEEL_RADIUS) / COUNTS_PER_REV;

    TickType_t lastWake = xTaskGetTickCount();

    bool  initialized = false;
    bool  motorActive = false;
    float positionOffset = 0.0f;
    float previousPosition = 0.0f;
    float previousPitch = 0.0f;

    while (true) {

        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(10));

        // Balancing dimatikan: lepas kendali motor (agar tes L/R bisa jalan)
        if (!balancingEnabled) {
            if (motorActive) {
                motor.setWalkSigned(0);
                motorActive = false;
            }
            initialized = false;
            continue;
        }
        motorActive = true;

        // Tunggu pembacaan IMU pertama
        float pitchDeg;
        bool pitchReady;

        portENTER_CRITICAL(&dataMux);
        pitchDeg = global_pitch;
        pitchReady = global_pitch_ready;
        portEXIT_CRITICAL(&dataMux);

        if (!pitchReady) {
            motor.setWalkSigned(0);
            continue;
        }

        float pitch = wrapAngle180(pitchDeg - 180.0f) * DEG_TO_RAD;
        float count = (float)encoder.getRightCount();

        // Robot jatuh: matikan motor, mulai ulang saat sudah tegak
        if (fabsf(pitch) > MAX_TILT_RAD) {
            motor.setWalkSigned(0);
            initialized = false;
            continue;
        }

        // Inisialisasi state (posisi 0 = titik saat mulai seimbang)
        if (!initialized) {
            positionOffset = count;
            previousPosition = 0.0f;
            previousPitch = pitch;
            initialized = true;
            motor.setWalkSigned(0);
            continue;
        }

        // Estimasi state (beda hingga)
        float position = (count - positionOffset) * DISTANCE_PER_COUNT;
        float velocity = (position - previousPosition) / CONTROL_DT;

        float pitchRate =
            wrapAngle180((pitch - previousPitch) * RAD_TO_DEG)
            * DEG_TO_RAD / CONTROL_DT;

        // LQR diskrit
        float u = -(K[0] * position
                  + K[1] * velocity
                  + K[2] * pitch
                  + K[3] * pitchRate);

        motor.setWalkSigned(torqueToPWM(u));

        publishLqrState(position, velocity, pitchRate, u);

        previousPosition = position;
        previousPitch = pitch;
    }
}

// ============================================================
// SETUP
// ============================================================

void setup()
{
    Serial.begin(115200);
    Serial.setTimeout(20);

    if (!displayController.begin()) {
        Serial.println("OLED initialization failed!");
        while (true) delay(1000);
    }
    showStatus("STARTING...");

    motor.begin();
    encoder.begin();

    i2cMutex = xSemaphoreCreateMutex();
    if (i2cMutex == NULL) {
        showStatus("MUTEX ERROR");
        while (true) delay(1000);
    }

    // BNO055 (ulangi sampai terdeteksi)
    while (!bnoController.begin()) {
        showStatus("BNO055 ERROR");
        delay(1000);
    }
    showStatus("BNO055 READY");

    // WiFi + UDP (timeout 10 detik; robot tetap bisa seimbang tanpa WiFi)
    showStatus("WIFI CONNECTING");
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) {
        delay(250);
    }

    if (WiFi.status() == WL_CONNECTED) {
        WiFi.localIP().toString().toCharArray(global_ip, sizeof(global_ip));
        udpReady = udp.begin(UDP_PORT);
        Serial.print("ESP32 IP: ");
        Serial.println(global_ip);
    } else {
        Serial.println("WiFi gagal, lanjut tanpa UDP");
    }

    xTaskCreatePinnedToCore(taskBNO055, "BNO055", 4096, NULL, 3, NULL, 0);
    xTaskCreatePinnedToCore(taskDisplay, "Display", 4096, NULL, 1, NULL, 0);
    xTaskCreatePinnedToCore(taskLQR, "LQR", 4096, NULL, 4, NULL, 1);

    Serial.println("TWABR Ready! Type HELP for commands.");
}

// ============================================================
// LOOP: RPM (untuk OLED), UDP, Serial
// ============================================================

void loop()
{
    static unsigned long lastRPMUpdate = 0;

    if (millis() - lastRPMUpdate >= 50) {
        lastRPMUpdate = millis();

        float rpmL = encoder.getLeftRPM();
        float rpmR = encoder.getRightRPM();

        portENTER_CRITICAL(&dataMux);
        global_rpm_left = rpmL;
        global_rpm_right = rpmR;
        portEXIT_CRITICAL(&dataMux);
    }

    if (udpReady && udp.parsePacket() > 0) {
        char packet[64];
        int len = udp.read(packet, sizeof(packet) - 1);

        if (len > 0) {
            packet[len] = '\0';
            command.processCommand(packet);
        }
    }

    if (Serial.available()) {
        command.processCommand(Serial.readStringUntil('\n'));
    }
}