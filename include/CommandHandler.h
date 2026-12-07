// CommandHandler.h
#ifndef COMMAND_HANDLER_H
#define COMMAND_HANDLER_H

#include <Arduino.h>
#include "MotorController.h"

class CommandHandler {
public:
    explicit CommandHandler(MotorController &motorController);

    void processCommand(String cmd);

private:
    MotorController &motor;

    void printHelp();
};

#endif