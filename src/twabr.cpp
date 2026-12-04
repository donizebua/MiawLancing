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
#include "DistanceSensor.h"
#include "MotorEncoder.h"

// ============================================================
// OBJECTS
// ============================================================

MotorController motor;
BNO055Controller bnoController;
CommandHandler command(motor);

DisplayController displayController;

// Sesuaikan dengan pemetaan pin board ESP32.
#define HCSR04_TRIG_PIN 4
#define HCSR04_ECHO_PIN 18
#define ENCODER_A_RIGHT 33
#define ENCODER_B_RIGHT 32
#define ENCODER_A_LEFT 34
#define ENCODER_B_LEFT 35

// Constant

constexpr float K[4] = {
    -0.11180999771559,
    -0.126618745203101,
    -0.651226906928065,
    -0.0451212280359275
};

constexpr float WHEEL_RADIUS = 0.03325f;
constexpr float COUNTS_PER_REV = 1655.0f;

constexpr float TORQUE_NOMINAL = 0.0431492f;
constexpr float CONTROL_DT = 0.01f;

float wrapAngle180(float angle)
{
    while (angle >= 180.0f) angle -= 360.0f;
    while (angle < -180.0f) angle += 360.0f;
    return angle;
}

int torqueToPWM(float torque)
{
    float pwm = (torque / TORQUE_NOMINAL) * 255.0f;

    return (int)constrain(pwm, -255.0f, 255.0f);
}

DistanceSensor distanceSensor(
    HCSR04_TRIG_PIN,
    HCSR04_ECHO_PIN
);

MotorEncoder encoder(
    ENCODER_A_RIGHT, ENCODER_B_RIGHT,
    ENCODER_A_LEFT, ENCODER_B_LEFT
);

WiFiUDP udp;

const unsigned int localPort = 4210;
const char* ssid = "abadam 4G";
const char* password = "C3kut9625!";

char packet[256];

// ============================================================
// SHARED DATA
// ============================================================

volatile bool global_pitch_ready = false;

float initialCount = 0.0f;

volatile float global_pitch = 0.0f;
volatile float global_distance = -1.0f;

volatile int global_pwm_left = 0;
volatile int global_pwm_right = 0;

volatile float global_rpm_left = 0;

volatile float global_rpm_right = 0;

char global_ip[16];

volatile uint32_t global_imu_interval = 0;

// Critical section untuk shared data
portMUX_TYPE dataMux = portMUX_INITIALIZER_UNLOCKED;

// Mutex untuk shared I2C bus
SemaphoreHandle_t i2cMutex;

// ============================================================
// TASK 1: BNO055
// Core 0 | 100 Hz
// ============================================================

void taskBNO055(void *parameter)
{
    TickType_t lastWake = xTaskGetTickCount();

    while (true) {

        if (xSemaphoreTake(i2cMutex, portMAX_DELAY) == pdTRUE) {

            bool updated = bnoController.update();

            if (updated) {

                float meas_pitch = bnoController.getPitch();
                uint32_t interval = bnoController.getInterval();

                portENTER_CRITICAL(&dataMux);

                global_pitch = meas_pitch;
                global_imu_interval = interval;
                global_pitch_ready = true;

                portEXIT_CRITICAL(&dataMux);

                if (command.isImuEchoEnabled()) {

                    Serial.print("Interval = ");
                    Serial.println(interval);

                    Serial.print("Pitch = ");
                    Serial.println(meas_pitch);
                }
            }

            xSemaphoreGive(i2cMutex);
        }

        vTaskDelayUntil(
            &lastWake,
            pdMS_TO_TICKS(10)
        );
    }
}

// ============================================================
// TASK 2: HC-SR04
// Core 0 | 20 Hz
// ============================================================

void taskDistance(void *parameter)
{
    TickType_t lastWake = xTaskGetTickCount();

    while (true) {

        float meas_dist = distanceSensor.readDistance();

        portENTER_CRITICAL(&dataMux);

        global_distance = meas_dist;

        portEXIT_CRITICAL(&dataMux);

        vTaskDelayUntil(
            &lastWake,
            pdMS_TO_TICKS(50)
        );
    }
}

// ============================================================
// TASK 3: OLED
// Core 0 | 10 Hz
// ============================================================

void taskDisplay(void *parameter)
{
    TickType_t lastWake = xTaskGetTickCount();

    while (true) {

        float disp_pitch;
        float disp_dist;
        int pwmLeft;
        int pwmRight;
        float rpmRight;
        float rpmLeft;
        char ip[16];

        // Mengambil snapshot shared data
        portENTER_CRITICAL(&dataMux);

        disp_pitch = global_pitch;
        disp_dist = global_distance;
        pwmLeft = global_pwm_left;
        pwmRight = global_pwm_right;
        rpmRight = global_rpm_right;
        rpmLeft = global_rpm_left;
        strncpy(ip, global_ip, sizeof(ip) - 1);
        ip[sizeof(ip) - 1] = '\0';

        portEXIT_CRITICAL(&dataMux);

        // Proteksi akses I2C
        if (xSemaphoreTake(i2cMutex, portMAX_DELAY) == pdTRUE) {

            displayController.update(
                disp_pitch,
                disp_dist,
                pwmLeft,
                pwmRight,
                rpmRight,
                rpmLeft,
                ip
            );

            xSemaphoreGive(i2cMutex);
        }

        vTaskDelayUntil(
            &lastWake,
            pdMS_TO_TICKS(100)
        );
    }
}

// ============================================================
// TASK 4: LQR CONTROLLER
// Core 1 | 100 Hz
// ============================================================

void taskLQR(void *parameter)
{
    TickType_t lastWake = xTaskGetTickCount();

    float previousPosition = 0.0f;
    float previousPitch = 0.0f;

    bool initialized = false;

    constexpr float DISTANCE_PER_COUNT =
        (2.0f * PI * WHEEL_RADIUS) / COUNTS_PER_REV;

    while (true) {

        // ----------------------------------------------------
        // WAIT FOR FIRST VALID IMU READING
        // ----------------------------------------------------

        float pitchDeg;
        bool pitchReady;

        portENTER_CRITICAL(&dataMux);

        pitchDeg = global_pitch;
        pitchReady = global_pitch_ready;

        portEXIT_CRITICAL(&dataMux);

        if (!pitchReady) {

            motor.setWalkSigned(0);

            vTaskDelayUntil(
                &lastWake,
                pdMS_TO_TICKS(10)
            );

            continue;
        }

        // ----------------------------------------------------
        // ENCODER POSITION (RIGHT ENCODER ONLY)
        // ----------------------------------------------------

        float count = (float)encoder.getRightCount();

        float position = (count - initialCount)
                       * DISTANCE_PER_COUNT;

        // ----------------------------------------------------
        // PITCH
        // ----------------------------------------------------

        float pitch = wrapAngle180(pitchDeg - 180.0f)
                    * DEG_TO_RAD;

        // ----------------------------------------------------
        // INITIALIZE PREVIOUS STATE
        // ----------------------------------------------------

        if (!initialized) {

            previousPosition = position;
            previousPitch = pitch;

            initialized = true;

            motor.setWalkSigned(0);

            vTaskDelayUntil(
                &lastWake,
                pdMS_TO_TICKS(10)
            );

            continue;
        }

        // ----------------------------------------------------
        // STATE ESTIMATION
        // ----------------------------------------------------

        float velocity = (position - previousPosition)
                       / CONTROL_DT;

        float pitchDifference = wrapAngle180(
            (pitch - previousPitch) * RAD_TO_DEG
        );

        float pitchRate = pitchDifference
                        * DEG_TO_RAD
                        / CONTROL_DT;

        // ----------------------------------------------------
        // DISCRETE LQR
        // u[k] = -Kx[k]
        // ----------------------------------------------------

        float u = -(K[0] * position
                  + K[1] * velocity
                  + K[2] * pitch
                  + K[3] * pitchRate);

        // ----------------------------------------------------
        // TORQUE TO PWM
        // ----------------------------------------------------

        int pwm = torqueToPWM(u);

        // ----------------------------------------------------
        // MOTOR OUTPUT WITH WALK COMPENSATION
        // ----------------------------------------------------

        motor.setWalkSigned(pwm);

        // ----------------------------------------------------
        // UPDATE DISPLAY DATA
        // ----------------------------------------------------

        int direction = (pwm > 0) ? 1 : (pwm < 0 ? -1 : 0);

        int magnitude = abs(pwm);

        int rightPWM = (magnitude == 0)
                     ? 0
                     : constrain(
                           (int)roundf(0.8654f * magnitude + 8.066f),
                           0,
                           255
                       );

        portENTER_CRITICAL(&dataMux);

        global_pwm_left = pwm;
        global_pwm_right = direction * rightPWM;

        portEXIT_CRITICAL(&dataMux);

        // ----------------------------------------------------
        // UPDATE PREVIOUS STATE
        // ----------------------------------------------------

        previousPosition = position;
        previousPitch = pitch;

        // ----------------------------------------------------
        // 10 ms PERIODIC EXECUTION
        // ----------------------------------------------------

        vTaskDelayUntil(
            &lastWake,
            pdMS_TO_TICKS(10)
        );
    }
}

// ============================================================
// SETUP
// ============================================================


void setup()
{
    Serial.begin(115200);

    // --------------------------------------------------------
    // OLED INITIALIZATION (CRITICAL)
    // --------------------------------------------------------

    if (!displayController.begin()) {
        Serial.println("OLED initialization failed!");

        while (true) {
            delay(1000);
        }
    }

    displayController.update(
        0.0f,
        -1.0f,
        0,
        0,
        0,
        0,
        "STARTING..."
    );

    Serial.println("OLED initialized!");

    // --------------------------------------------------------
    // MOTOR
    // --------------------------------------------------------

    motor.begin();


    // --------------------------------------------------------
    // ENCODER
    // --------------------------------------------------------

    encoder.begin();
    initialCount = (float)encoder.getRightCount();

    // --------------------------------------------------------
    // INITIALIZE I2C MUTEX
    // --------------------------------------------------------

    i2cMutex = xSemaphoreCreateMutex();

    while (i2cMutex == NULL) {

        Serial.println("I2C Mutex creation failed!");

        displayController.update(
            0.0f, -1.0f, 0, 0, 0, 0,
            "MUTEX ERROR"
        );

        vTaskDelay(pdMS_TO_TICKS(500));

        i2cMutex = xSemaphoreCreateMutex();
    }

    Serial.println("I2C Mutex initialized!");

    displayController.update(
        0.0f, -1.0f, 0, 0, 0, 0,
        "MUTEX READY"
    );

    delay(500);

    // --------------------------------------------------------
    // BNO055
    // --------------------------------------------------------

    bool bnoReady = false;

    while (!bnoReady) {

        if (xSemaphoreTake(i2cMutex, portMAX_DELAY) == pdTRUE) {

            bnoReady = bnoController.begin();

            xSemaphoreGive(i2cMutex);
        }

        if (!bnoReady) {

            Serial.println("BNO055 tidak terdeteksi!");

            displayController.update(
                0.0f, -1.0f, 0, 0, 0, 0,
                "BNO055 ERROR"
            );

            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }

    Serial.println("BNO055 initialized!");

    displayController.update(
        0.0f, -1.0f, 0, 0, 0, 0,
        "BNO055 READY"
    );

    delay(500);

    // --------------------------------------------------------
    // HC-SR04
    // --------------------------------------------------------

    distanceSensor.begin();

    Serial.println("HC-SR04 initialized!");

    displayController.update(
        0.0f, -1.0f, 0, 0, 0, 0,
        "HCSR04 READY"
    );

    delay(500);

    // --------------------------------------------------------
    // WIFI
    // --------------------------------------------------------

    Serial.println("Connecting to WiFi...");

    displayController.update(
        0.0f, -1.0f, 0, 0, 0, 0,
        "WIFI CONNECTING"
    );

    WiFi.begin(ssid, password);

    while (WiFi.status() != WL_CONNECTED) {

        Serial.println("Waiting for WiFi...");

        vTaskDelay(pdMS_TO_TICKS(500));
    }

    Serial.println("WiFi Connected!");

    String ip = WiFi.localIP().toString();

    ip.toCharArray(global_ip, sizeof(global_ip));

    Serial.print("ESP32 IP: ");
    Serial.println(global_ip);

    displayController.update(
        0.0f, -1.0f, 0, 0, 0, 0,
        "WIFI CONNECTED"
    );

    delay(500);

    // --------------------------------------------------------
    // UDP
    // --------------------------------------------------------

    if (udp.begin(localPort)) {

        Serial.print("UDP listening on port: ");
        Serial.println(localPort);

        displayController.update(
            0.0f, -1.0f, 0, 0, 0, 0,
            "UDP READY"
        );

    } else {

        Serial.println("UDP initialization failed!");

        displayController.update(
            0.0f, -1.0f, 0, 0, 0, 0,
            "UDP ERROR"
        );
    }

    delay(500);

    // --------------------------------------------------------
    // FREERTOS TASKS
    // --------------------------------------------------------

    xTaskCreatePinnedToCore(
        taskBNO055,
        "BNO055 Task",
        4096,
        NULL,
        3,
        NULL,
        0
    );

    xTaskCreatePinnedToCore(
        taskDistance,
        "Distance Task",
        4096,
        NULL,
        1,
        NULL,
        0
    );

    xTaskCreatePinnedToCore(
        taskDisplay,
        "Display Task",
        4096,
        NULL,
        1,
        NULL,
        0
    );

    xTaskCreatePinnedToCore(
        taskLQR,
        "LQR Task",
        4096,
        NULL,
        4,
        NULL,
        1
    );

    Serial.println("TWABR Ready!");
    Serial.println("Type HELP for commands.");
}


// ============================================================
// LOOP
// Core Arduino utama
// ============================================================

void loop()
{    static unsigned long lastRPMUpdate = 0;

    if (millis() - lastRPMUpdate >= 50) {

        lastRPMUpdate = millis();

        float rpmLeft = encoder.getLeftRPM();
        float rpmRight = encoder.getRightRPM();

        portENTER_CRITICAL(&dataMux);

        global_rpm_left = rpmLeft;
        global_rpm_right = rpmRight;

        portEXIT_CRITICAL(&dataMux);
    }

    // --------------------------------------------------------
    // UDP RECEIVER
    // --------------------------------------------------------

    int packetSize = udp.parsePacket();

    if (packetSize > 0) {

        int len = udp.read(
            packet,
            sizeof(packet) - 1
        );

        if (len > 0) {

            packet[len] = '\0';

            Serial.print("Received = ");
            Serial.println(packet);

            command.processCommand(packet);
        }
    }

    // --------------------------------------------------------
    // SERIAL COMMAND
    // --------------------------------------------------------

    if (Serial.available()) {

        String cmd = Serial.readStringUntil('\n');

        command.processCommand(cmd);
    }

    // --------------------------------------------------------
    // TEST ENCODER
    // --------------------------------------------------------
    // static unsigned long lastEncoderPrint = 0;

    // if (millis() - lastEncoderPrint >= 100) {

    //     lastEncoderPrint = millis();

    //     Serial.print("Right: ");
    //     Serial.print(encoder.getRightCount());

    //     Serial.print(" | Left: ");
    //     Serial.println(encoder.getLeftCount());
    // }

}