
#ifndef COMMAND_HANDLER_H
#define COMMAND_HANDLER_H

#include <Arduino.h>
#include "MotorController.h"

class CommandHandler {
public:
    CommandHandler(MotorController &motorController);
    void processCommand(String cmd);
    bool isImuEchoEnabled() const {
        return imuEchoEnabled;
    }

private:
    MotorController &motor;
    void printHelp();
    volatile bool imuEchoEnabled = false;
};

#endif
