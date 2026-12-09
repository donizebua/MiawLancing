// DisplayController.h

#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_ADDRESS 0x3C

// Semua data yang mungkin ditampilkan. Tambahkan field baru di sini
// kalau ada halaman yang butuh data baru.
struct DisplayData {
    float pitch = 0.0f;       // derajat, 0 = tegak
    float position = 0.0f;    // m
    float velocity = 0.0f;    // m/s
    float pitchRate = 0.0f;   // rad/s
    float u = 0.0f;           // torsi, N.m

    int pwmLeft = 0;
    int pwmRight = 0;
    float rpmLeft = 0.0f;
    float rpmRight = 0.0f;
    float current = 0.0f;

    char ip[16] = "";
};

class DisplayController {
public:
    DisplayController();
    bool begin();

    // Gambar halaman yang sedang aktif
    void update(const DisplayData& data);

    // Pengaturan halaman (index mulai dari 0)
    void setPage(uint8_t page);
    void nextPage();
    uint8_t getPage() const;
    uint8_t getPageCount() const;

private:
    Adafruit_SSD1306 display;
    volatile uint8_t currentPage = 0;
};