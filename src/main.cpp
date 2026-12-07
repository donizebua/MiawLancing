// main.cpp
#include <Arduino.h>
#include <stdlib.h>

#define START_BTN 8

// Pin configuration
#define AIN1    5
#define AIN2    6
#define NSLEEP  7

#define ENC_A 2
#define ENC_B 3
#define PPR 820
#define SAMPLE_INTERVAL 50.0
#define PID_INTERVAL 50.0
float KP = 3.0;
float KI = 6.0;
float KD = 0.01;

float dt = PID_INTERVAL / 1000.0;
float error = 0;
float lastError = 0;
float rpm = 0;
float proposional = 0;
float integral = 0;
float derivative = 0;

bool start_condition = false;
float setpoint = 0;

unsigned long sampleLastMillis = 0;
unsigned long pidLastMillis = 0;

// Motor configuration
int pwmValue = 0;
bool standby = true;
bool direction = false; // true = forward, false = reverse

volatile long encoderCount = 0;
long lastCount = 0;

String input;

void encoderISR() {
    if (digitalRead(ENC_B) == HIGH){
        encoderCount ++;
    }
    else {
        encoderCount --;
    }
}

long readEncoder(){
    long count;

    noInterrupts();
    count = encoderCount;
    interrupts();

    return count;
}

void doMotor(){
    if (!standby) {
        if (direction) {
            analogWrite(AIN1, pwmValue);
            digitalWrite(AIN2, LOW);
        }
        else {
            digitalWrite(AIN1, LOW);
            analogWrite(AIN2, pwmValue);
        }
    }
}

// Set motor PWM
void setPWM(int value) {
    pwmValue = constrain(value, 0, 255);
    doMotor();

    // Serial.print("PWM: ");
    // Serial.println(pwmValue);
}

// Set motor direction
void setDirection(bool forward) {
    direction = forward;
    doMotor();

    Serial.print("Direction: ");
    Serial.println(direction ? "FORWARD" : "REVERSE");
}

// Standby control
void setStandby(bool state) {
    standby = state;

    if (standby) {
        analogWrite(AIN1, 0);
        analogWrite(AIN2, 0);
        digitalWrite(NSLEEP, LOW);

        Serial.println("DRV8833: STANDBY");
    }
    else {
        digitalWrite(NSLEEP, HIGH);
        setDirection(direction);

        Serial.println("DRV8833: ACTIVE");
    }
}

// Process serial command
void processCommand(String cmd) {
    cmd.trim();
    cmd.toUpperCase();

    if (cmd.startsWith("PWM ")) {
        String value = cmd.substring(4);

        if (value.length() == 0) {
            Serial.println("Invalid PWM value");
            return;
        }

        for (unsigned int i = 0; i < value.length(); i++) {
            if (!isDigit(value[i])) {
                Serial.println("Invalid PWM value");
                return;
            }
        }

        int pwm = value.toInt();

        if (pwm > 255) {
            Serial.println("PWM range: 0-255");
            return;
        }

        setPWM(pwm);
    }

    else if (cmd.startsWith("KP ")) {
        String value = cmd.substring(3);
        value.trim();

        if (value.length() == 0) {
            Serial.println("Invalid KP value");
            return;
        }

        char *endPtr;
        float temp = strtod(value.c_str(), &endPtr);

        if (endPtr == value.c_str() || *endPtr != '\0' || temp < 0) {
            Serial.println("Invalid KP value");
            return;
        }

        KP = (float)temp;
    }

    else if (cmd.startsWith("KI ")) {
        String value = cmd.substring(3);
        value.trim();

        if (value.length() == 0) {
            Serial.println("Invalid KI value");
            return;
        }

        char *endPtr;
        float temp = strtod(value.c_str(), &endPtr);

        if (endPtr == value.c_str() || *endPtr != '\0' || temp < 0) {
            Serial.println("Invalid KI value");
            return;
        }

        KI = (float)temp;
    }

    else if (cmd.startsWith("KD ")) {
        String value = cmd.substring(3);
        value.trim();

        if (value.length() == 0) {
            Serial.println("Invalid KD value");
            return;
        }

        char *endPtr;
        float temp = strtod(value.c_str(), &endPtr);

        if (endPtr == value.c_str() || *endPtr != '\0' || temp < 0) {
            Serial.println("Invalid KD value");
            return;
        }

        KD = (float)temp;
    }

    else if (cmd.startsWith("SP ")) {
        String value = cmd.substring(3);
        value.trim();

        if (value.length() == 0) {
            Serial.println("Invalid SP value");
            return;
        }

        char *endPtr;
        float temp = strtod(value.c_str(), &endPtr);

        if (endPtr == value.c_str() || *endPtr != '\0' || temp < 0) {
            Serial.println("Invalid SP value");
            return;
        }

        setpoint = (float)temp;
    }

    else if (cmd == "FORWARD") {
        setDirection(true);
    }

    else if (cmd == "REVERSE") {
        setDirection(false);
    }

    else if (cmd == "SLEEP") {
        setStandby(true);
    }

    else if (cmd == "WAKE") {
        setStandby(false);
    }

    else if (cmd == "STATUS") {
        Serial.print("PWM: ");
        Serial.println(pwmValue);

        Serial.print("Direction: ");
        Serial.println(direction ? "FORWARD" : "REVERSE");

        Serial.print("Mode: ");
        Serial.println(standby ? "STANDBY" : "ACTIVE");
    }

    else if (cmd == "HELP") {
        Serial.println("PWM <0-255>");
        Serial.println("FORWARD");
        Serial.println("REVERSE");
        Serial.println("SLEEP");
        Serial.println("WAKE");
        Serial.println("STATUS");
        Serial.println("HELP");
    }

    else {
        Serial.println("Unknown command");
    }
}

void doSerial(){
    if (Serial.available()) {
        char c = Serial.read();

        if (c == '\n' || c == '\r') {
            if (input.length() > 0) {
                processCommand(input);
                input = "";
            }
        }
        else if (input.length() < 32) {
            input += c;
        }
    }
}

void doRPM(){
    long count = readEncoder();

    if (millis()-sampleLastMillis > SAMPLE_INTERVAL){

        long deltaCount = count - lastCount;
        
        rpm = (deltaCount * 60000.0)/(PPR * SAMPLE_INTERVAL);

        lastCount = count;

        sampleLastMillis = millis();

        // Telemetry format:
        // DATA,time_ms,count,rpm

        Serial.print("DATA,");
        Serial.print(sampleLastMillis);
        Serial.print(",");
        Serial.print(setpoint);
        Serial.print(",");
        Serial.print(rpm, 2);
        Serial.print(",");
        Serial.print(error);
        Serial.print(",");
        Serial.println(pwmValue);
    }
}

void doStep() {
    if (digitalRead(START_BTN) == LOW){
        start_condition = true;
    }
    
    if (start_condition) {
        setStandby(false);
        setPWM(100);
    }
}

void doSP(){
    if(digitalRead(START_BTN) == LOW){
        setpoint = 60.0;
        start_condition = true;
    }
}

void doPID(){
    if (start_condition) {
        if (millis() - pidLastMillis > PID_INTERVAL){
            error = setpoint - rpm;
            
            proposional = KP * error;
            integral += KI * error * dt;
            derivative = KD * ((error - lastError) / dt);

            float PID = proposional + integral + derivative;

            int pwm = constrain(PID, 0, 255);

            lastError = error;
            pidLastMillis = millis();

            setPWM(pwm);
        }
    }
}

void setup() {
    pinMode(AIN1, OUTPUT);
    pinMode(AIN2, OUTPUT);
    pinMode(NSLEEP, OUTPUT);
    pinMode(START_BTN, INPUT_PULLUP);

    pinMode(ENC_A, INPUT_PULLUP);
    pinMode(ENC_B, INPUT_PULLUP);

    attachInterrupt(
        digitalPinToInterrupt(ENC_A),
        encoderISR,
        RISING
    );

    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, LOW);
    digitalWrite(NSLEEP, LOW);

    Serial.begin(115200);

    Serial.println("DRV8833 Controller Ready");
    Serial.println("Type HELP for commands");

    setStandby(false);
}

void loop() {
    doSerial();
    doRPM();
    // doStep();
    doSP();
    doPID();
}
