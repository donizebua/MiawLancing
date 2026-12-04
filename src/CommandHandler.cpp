
#include "CommandHandler.h"

extern volatile int global_pwm_left;
extern volatile int global_pwm_right;
extern portMUX_TYPE dataMux;

CommandHandler::CommandHandler(MotorController &motorController)
    : motor(motorController)
{
}

void CommandHandler::printHelp()
{
    Serial.println("Available commands:");
    Serial.println("L220  : Motor LEFT, PWM +220");
    Serial.println("L-100 : Motor LEFT, PWM -100");
    Serial.println("R220  : Motor RIGHT, PWM +220");
    Serial.println("R-100 : Motor RIGHT, PWM -100");
    Serial.println("L0 / R0 : Stop motor");
    Serial.println("IMUE : Enable continuous IMU reading");
    Serial.println("IMUD : Disable continuous IMU reading");
    Serial.println("HELP  : Show commands");
    Serial.println("WALK 170 : Set LEFT and RIGHT PWM automatically");
}

void CommandHandler::processCommand(String cmd)
{
    cmd.trim();
    cmd.toUpperCase();

    if (cmd == "HELP") {
        printHelp();
        return;
    }

    if (cmd == "IMUE") {
        imuEchoEnabled = true;
        Serial.println("IMU Echo Enabled");
        return;
    }

    if (cmd == "IMUD") {
        imuEchoEnabled = false;
        Serial.println("IMU Echo Disabled");
        return;
    }

    if (cmd.length() < 2) {
        Serial.println("Invalid command");
        return;
    }

    // ========================================================
    // WALK COMMAND
    // ========================================================

    if (cmd.startsWith("WALK ")) {

        String value = cmd.substring(5);
        value.trim();

        if (value.length() == 0) {
            Serial.println("Invalid WALK PWM");
            return;
        }

        for (unsigned int i = 0; i < value.length(); i++) {
            if (!isDigit(value[i])) {
                Serial.println("Invalid WALK PWM");
                return;
            }
        }

        int pwm = value.toInt();

        if (pwm < 0 || pwm > 255) {
            Serial.println("PWM range: 0 to 255");
            return;
        }

        motor.walk(pwm);

        int rightPWM = roundf(0.8654f * pwm + 8.066f);

        portENTER_CRITICAL(&dataMux);

        global_pwm_left = pwm;
        global_pwm_right = constrain(rightPWM, 0, 255);

        portEXIT_CRITICAL(&dataMux);

        return;
    }

    char motorID = cmd[0];

    if (motorID != 'L' && motorID != 'R') {
        Serial.println("Unknown motor. Use L or R.");
        return;
    }

    String value = cmd.substring(1);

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

    if (motorID == 'L') {
        motor.setMotor(LEFT, pwm);
    }
    else {
        motor.setMotor(RIGHT, pwm);
    }

    portENTER_CRITICAL(&dataMux);

    if (motorID == 'L') {
        global_pwm_left = pwm;
    }
    else {
        global_pwm_right = pwm;
    }

    portEXIT_CRITICAL(&dataMux);

    Serial.print("Motor ");
    Serial.print(motorID);
    Serial.print(" set to PWM: ");
    Serial.println(pwm);
}
