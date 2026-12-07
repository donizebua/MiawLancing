// CommandHandler.cpp
#include "CommandHandler.h"
#include "DisplayController.h"
extern DisplayController displayController;

// Didefinisikan di twabr.cpp
extern volatile bool balancingEnabled;

CommandHandler::CommandHandler(MotorController &motorController)
    : motor(motorController)
{
}

void CommandHandler::printHelp()
{
    Serial.println("Commands:");
    Serial.println("ON      : Aktifkan kontrol balancing");
    Serial.println("OFF     : Matikan balancing (motor berhenti)");
    Serial.println("L<pwm>  : Tes motor kiri, -255..255 (hanya saat OFF)");
    Serial.println("R<pwm>  : Tes motor kanan, -255..255 (hanya saat OFF)");
    Serial.println("HELP    : Tampilkan perintah");
    Serial.println("NEXT    : Halaman OLED berikutnya");
    Serial.println("PAGE <n> : Pilih halaman OLED");

}

void CommandHandler::processCommand(String cmd)
{
    cmd.trim();
    cmd.toUpperCase();

    if (cmd == "HELP") {
        printHelp();
        return;
    }

    if (cmd == "ON") {
        balancingEnabled = true;
        Serial.println("Balancing ON");
        return;
    }

    if (cmd == "OFF") {
        balancingEnabled = false;   // task LQR yang mematikan motor
        Serial.println("Balancing OFF");
        return;
    }

    if (cmd == "NEXT") {
        displayController.nextPage();
        Serial.print("Page ");
        Serial.println(displayController.getPage() + 1);
        return;
    }

    if (cmd.startsWith("PAGE ")) {
        int n = cmd.substring(5).toInt();

        if (n >= 1 && n <= displayController.getPageCount()) {
            displayController.setPage(n - 1);
            Serial.print("Page ");
            Serial.println(n);
        } else {
            Serial.print("Page range: 1-");
            Serial.println(displayController.getPageCount());
        }
        return;
    }

    if (cmd.length() >= 2 && (cmd[0] == 'L' || cmd[0] == 'R')) {

        if (balancingEnabled) {
            Serial.println("Ditolak: kirim OFF dulu");
            return;
        }

        const char* start = cmd.c_str() + 1;
        char* end;
        long pwm = strtol(start, &end, 10);

        if (end == start || *end != '\0') {
            Serial.println("Invalid PWM value");
            return;
        }

        if (pwm < -255 || pwm > 255) {
            Serial.println("PWM range: -255 to 255");
            return;
        }

        motor.setMotor(cmd[0] == 'L' ? LEFT : RIGHT, (int)pwm);

        Serial.print("Motor ");
        Serial.print(cmd[0]);
        Serial.print(" PWM: ");
        Serial.println(pwm);
        return;
    }

    Serial.println("Unknown command");
}