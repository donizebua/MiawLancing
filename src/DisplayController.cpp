#include "DisplayController.h"

DisplayController::DisplayController()
    : display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1)
{
}

bool DisplayController::begin()
{
    if (!display.begin(
        SSD1306_SWITCHCAPVCC,
        OLED_ADDRESS
    )) {
        return false;
    }

    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);

    display.setCursor(0, 0);
    display.println("MiawLancing System");
    delay(1000);
    display.println("Initializing...");
    delay(500);
    display.display();

    return true;
}

void DisplayController::update(
    float pitch,
    float distance,
    int pwmLeft,
    int pwmRight,
    float rpmRight,
    float rpmLeft,
    char ip[16]
) {
    display.clearDisplay();

    display.setTextSize(1);
    display.setCursor(0, 0);

    display.println("MiawLancing MONITOR");
    display.drawLine(0, 10, 128, 10, SSD1306_WHITE);

    display.setCursor(0, 15);
    display.print("Pitch: ");
    display.print(pitch, 2);
    display.println(" deg");

    display.setCursor(0, 27);
    display.print("Distance: ");

    if (distance < 0) {
        display.println("No Echo");
    } else {
        display.print(distance, 1);
        display.println(" cm");
    }

    // display.setCursor(0, 39);
    // display.print("PWM   L: ");
    // display.println(pwmLeft);

    // display.setCursor(88, 39);
    // display.print("R: ");
    // display.println(pwmRight);

    display.setCursor(0, 39);
    display.print("RPM  L: ");
    display.println(rpmLeft);

    display.setCursor(80, 39);
    display.print("R: ");
    display.println(rpmRight);

    // IP - Baris bawah
    display.setCursor(0, 53);
    display.print("IP:");
    display.print(ip);

    display.display();
}