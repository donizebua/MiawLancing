#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>   

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_ADDRESS 0x3C

class DisplayController {
public:
    DisplayController();
    bool begin();

    void update(
        float pitch,
        float distance,
        int pwmLeft,
        int pwmRight,
        float rpmRight,
        float rpmLeft,
        char ip[16]
    );

private:
    Adafruit_SSD1306 display;

};