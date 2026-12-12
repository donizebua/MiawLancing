// twabr.cpp
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include <cstring>
#include <Adafruit_INA219.h>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>

#include "MotorController.h"
#include "BNO055Controller.h"
#include "CommandHandler.h"
#include "DisplayController.h"
#include "MotorEncoder.h"
#include "CurrentController.h"

// ============================================================
// KONFIGURASI
// ============================================================
constexpr float K[4] = {
    -0.0773f,
    -0.0915f,
    -0.5755f,
    -0.0456f
};

constexpr float WHEEL_RADIUS    = 0.03325f;
constexpr float COUNTS_PER_REV  = 450.0f;
constexpr float TORQUE_NOMINAL  = 0.0431492f * 3.0f;
constexpr float CONTROL_DT      = 0.01f; // 10ms
constexpr float MAX_TILT_RAD    = 50.0f * DEG_TO_RAD;   // batas jatuh

constexpr float SHUNT_RESISTANCE = 0.1f; // Ohm

constexpr float MOTOR_KT = 0.10896f;

// Isi sesuai jaringan Anda (jangan commit ke repo publik)
const char* WIFI_SSID     = "Al-Fatih";
const char* WIFI_PASSWORD = "Al-Fatih";
const unsigned int UDP_PORT = 4210;

const char* PC_IP = "10.132.133.140";
const unsigned int PC_UDP_PORT = 4211;

// ============================================================
// OBJEK
// ============================================================

CurrentController currentController(0.0f, 0.0f);
MotorController   motor;
BNO055Controller  bnoController;
CommandHandler    command(motor);
DisplayController displayController;
MotorEncoder      encoder;
WiFiUDP           udp;
bool              udpReady = false;

Adafruit_INA219 ina219;
bool inaReady = false;

// ============================================================
// SHARED DATA
// ============================================================

volatile bool  controlEnabled = true;   // diubah lewat perintah ON/OFF
volatile bool  global_pitch_ready = false;
volatile float global_pitch = 0.0f;
volatile float global_rpm_left = 0.0f;
volatile float global_rpm_right = 0.0f;
char global_ip[16] = "NO WIFI";

volatile float global_x = 0.0f;
volatile float global_v = 0.0f;
volatile float global_pitch_rate = 0.0f;
volatile float global_u = 0.0f;

volatile float global_current = 0.0f;

portMUX_TYPE dataMux = portMUX_INITIALIZER_UNLOCKED;
SemaphoreHandle_t i2cMutex;   // BNO055 dan OLED berbagi bus I2C

// ============================================================
// HELPER
// ============================================================

void publishTorque(float u)
{
    portENTER_CRITICAL(&dataMux);
    global_u = u;
    portEXIT_CRITICAL(&dataMux);
}

float wrapAngle180(float angle)
{
    while (angle >= 180.0f) angle -= 360.0f;
    while (angle < -180.0f) angle += 360.0f;
    return angle;
}



    int torqueToPWM(float u)
    {
        constexpr float U_MAX = 0.2f;

        constexpr float PWM_MIN = 138.0f;
        constexpr float PWM_MAX = 255.0f;

        // Semakin besar, semakin landai di awal.
        constexpr float EXPONENT = 3.0f;

        float magnitude = fabsf(u);

        if (magnitude < 1e-6f) {
            return 0;
        }

        float x = constrain(magnitude / U_MAX, 0.0f, 1.0f);

        float pwm = PWM_MIN +
            powf(x, EXPONENT) * (PWM_MAX - PWM_MIN);

        int signedPWM = (u > 0.0f) ? (int)pwm : -(int)pwm;

        return constrain(signedPWM, -255, 255);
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

void sendTelemetry()
{
    static unsigned long lastTelemetry = 0;

    if (millis() - lastTelemetry < 100) return;
    lastTelemetry = millis();

    float x, x_dot, theta, theta_dot, u, pitch, current;

    portENTER_CRITICAL(&dataMux);
    pitch      = global_pitch;
    x          = global_x;
    x_dot      = global_v;
    theta_dot  = global_pitch_rate;
    u          = global_u;
    current    = global_current;
    portEXIT_CRITICAL(&dataMux);

    pitch = wrapAngle180(pitch - 180.0f);

    theta = pitch * DEG_TO_RAD;

    int pwm_r = motor.getRightPWM();
    int pwm_l = motor.getLeftPWM();

    char packet[128];

    snprintf(packet, sizeof(packet),
        "%.5f,%.3f,%d,%d,%.5f,%.5f,%.5f,%.5f,%.5f",
        u, pitch, pwm_r, pwm_l, x, x_dot, theta, theta_dot, current
    );

    udp.beginPacket(PC_IP, PC_UDP_PORT);
    udp.write((uint8_t*)packet, strlen(packet));
    udp.endPacket();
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
        data.current   = global_current;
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
    float positionOffset = 0.0f;
    float previousPosition = 0.0f;
    float previousPitch = 0.0f;
    float pitchDeg = 0.0f;
    bool pitchReady = false;

    while (true) {

        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(10));

        // Balancing dimatikan: lepas kendali motor (agar tes L/R bisa jalan)
        if (!controlEnabled) {
            if(initialized){
                motor.setWalkSigned(0);
                publishTorque(0.0f);
                initialized = false;
            }
            continue;
        }

        portENTER_CRITICAL(&dataMux);
        pitchDeg = global_pitch;
        pitchReady = global_pitch_ready;
        portEXIT_CRITICAL(&dataMux);

        if (!pitchReady) {
            motor.setWalkSigned(0);
            publishTorque(0.0f);
            continue;
        }

        constexpr float PITCH_OFFSET_DEG = -1.5f;
        float pitch = wrapAngle180(
            pitchDeg - 180.0f + PITCH_OFFSET_DEG
        ) * DEG_TO_RAD;
        float count = (float)encoder.getRightCount();

        // Robot jatuh: matikan motor, mulai ulang saat sudah tegak
        if (fabsf(pitch) > MAX_TILT_RAD) {
            motor.setWalkSigned(0);
            publishTorque(0.0f);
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
            publishTorque(0.0f);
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

        int pwm = torqueToPWM(u);

        motor.setWalkSigned(pwm);

        // motor.setWalkSigned(torqueToPWM(u));

        publishLqrState(position, velocity, pitchRate, u);

        previousPosition = position;
        previousPitch = pitch;
    }
}


// ============================================================
// TASK INA219 | Core 0 | 20 Hz
// ============================================================

void taskINA219(void *parameter)
{
    TickType_t lastWake = xTaskGetTickCount();
    float maCurrent = 0.0f;
    constexpr float alpha = 0.3f;
    float movAvr[3];
    float emaCurrent = 0.0f;
    int arr_length = (sizeof(movAvr)/sizeof(movAvr[0]));
    for(int i = 0; i < arr_length; i++){
        movAvr[i] = 0.0f;
    }

    while (true) {

        if (inaReady &&
            xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(2)) == pdTRUE) {

            // Baca tegangan pada shunt
            float shuntVoltage = ina219.getShuntVoltage_mV();

            // Hitung arus (milliAmpere)
            float current = shuntVoltage / (1000.0f*SHUNT_RESISTANCE);

            emaCurrent = alpha * current + (1.0f - alpha) * emaCurrent;
            
            for(int i = 0; i<arr_length - 1; i++){
                movAvr[i] = movAvr[i+1];
            }

            movAvr[arr_length - 1] = emaCurrent;
            
            float sum = 0;

            for(int i = 0; i < arr_length; i++){
                sum += movAvr[i];
            }

            maCurrent = sum/arr_length;

            xSemaphoreGive(i2cMutex);

            portENTER_CRITICAL(&dataMux);
            global_current = maCurrent;
            portEXIT_CRITICAL(&dataMux);
        }

        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(10));
    }
}


void taskCurrentControl(void *parameter)
{
    TickType_t lastWake = xTaskGetTickCount();

    while (true) {

        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(10));

        float u;
        float current;

        // Ambil data terbaru secara aman
        portENTER_CRITICAL(&dataMux);
        u = global_u;
        current = global_current;
        portEXIT_CRITICAL(&dataMux);

        // Balancing dinonaktifkan
        if (!controlEnabled) {
            currentController.reset();
            motor.setWalkSigned(0);
            continue;
        }

        // Referensi arus masing-masing motor
        float currentReference =
            fabsf(u) / (2.0f * MOTOR_KT);

        // Hitung output PI
        int pwm = currentController.update(
            currentReference,
            current,
            CONTROL_DT
        );

        // Tentukan arah motor dari tanda torsi LQR
        int signedPWM = 0;

        if (u > 0.0f) {
            signedPWM = pwm;
        }
        else if (u < 0.0f) {
            signedPWM = -pwm;
        }

        // Kirim PWM ke kedua motor
        motor.setWalkSigned(signedPWM);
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

    // INA219
    if (xSemaphoreTake(i2cMutex, portMAX_DELAY) == pdTRUE) {
        inaReady = ina219.begin();
        xSemaphoreGive(i2cMutex);
    }

    if (inaReady) {
        showStatus("INA219 READY");
    } else {
        showStatus("INA219 ERROR");
    }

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
    xTaskCreatePinnedToCore(taskINA219, "INA219", 4096, NULL, 2, NULL, 0);
    // xTaskCreatePinnedToCore(taskCurrentControl, "CurrentControl", 4096, NULL, 3, NULL, 1);

    Serial.println("TWABR Ready! Type HELP for commands.");
}

// ============================================================
// LOOP: RPM (untuk OLED), UDP, Serial
// ============================================================

void loop()
{
    static unsigned long lastRPMUpdate = 0;

    sendTelemetry();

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