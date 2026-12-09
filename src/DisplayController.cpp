// DisplayController.cpp
#include "DisplayController.h"

// ============================================================
// HALAMAN
// Tiap halaman = satu fungsi. Koordinat: y = 0, 10, 20, ... (font 6x8)
// Pojok kanan atas (x >= 110, y = 0) dipakai untuk penanda "1/2".
// ============================================================

using PageFn = void (*)(Adafruit_SSD1306&, const DisplayData&);

// Halaman 1: ringkasan
static void drawPageMain(Adafruit_SSD1306& d, const DisplayData& s)
{
    d.setCursor(0, 0);
    d.print("Pitch: ");
    d.print(s.pitch, 2);

    d.setCursor(0, 14);
    d.print("x: ");
    d.print(s.position * 100.0f, 1);   // m -> cm
    d.print(" cm");

    d.setCursor(0, 26);
    d.print("PWM L:");
    d.print(s.pwmLeft);
    d.print(" R:");
    d.print(s.pwmRight);

    d.setCursor(0, 38);
    d.print("RPM L:");
    d.print(s.rpmLeft, 0);
    d.print(" R:");
    d.print(s.rpmRight, 0);

    d.setCursor(0, 54);
    d.print("IP:");
    d.print(s.ip);
}

// Halaman 2: state dan output LQR
static void drawPageLqr(Adafruit_SSD1306& d, const DisplayData& s)
{
    d.setCursor(0, 0);
    d.print("x:");
    d.print(s.position, 4);
    d.print(" m");

    d.setCursor(0, 12);
    d.print("v:");
    d.print(s.velocity, 4);
    d.print(" m/s");

    d.setCursor(0, 24);
    d.print("th:");
    d.print(s.pitch * DEG_TO_RAD, 4);
    d.print(" rad");

    d.setCursor(0, 36);
    d.print("w:");
    d.print(s.pitchRate, 4);
    d.print(" rad/s");

    d.setCursor(0, 50);
    d.print("u:");
    d.print(s.u, 5);
    d.print(" Nm");
}

static void drawPageSub(Adafruit_SSD1306& d, const DisplayData& s)
{
    d.setCursor(0, 0);
    d.print("current: ");
    d.print(s.current, 1);
    d.print(" mA");

    // d.setCursor(0, 12);
    // d.print("v:");
    // d.print(s.velocity, 4);
    // d.print(" m/s");
}

// ============================================================
// TABEL HALAMAN
// Halaman baru: tulis fungsi drawPageXxx di atas, lalu tambahkan di sini.
// ============================================================

static const PageFn PAGES[] = {
    drawPageMain,
    drawPageLqr,
    drawPageSub,
    // drawPageXxx,
};

static constexpr uint8_t PAGE_COUNT = sizeof(PAGES) / sizeof(PAGES[0]);

// ============================================================
// KELAS
// ============================================================

DisplayController::DisplayController()
    : display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1)
{
}

bool DisplayController::begin()
{
    if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDRESS)) {
        return false;
    }

    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    return true;
}

void DisplayController::update(const DisplayData& data)
{
    uint8_t page = currentPage % PAGE_COUNT;

    display.clearDisplay();

    PAGES[page](display, data);

    // Penanda halaman, pojok kanan atas
    display.setCursor(110, 0);
    display.print(page + 1);
    display.print("/");
    display.print(PAGE_COUNT);

    display.display();
}

void DisplayController::setPage(uint8_t page)
{
    if (page < PAGE_COUNT) currentPage = page;
}

void DisplayController::nextPage()
{
    currentPage = (currentPage + 1) % PAGE_COUNT;
}

uint8_t DisplayController::getPage() const
{
    return currentPage;
}

uint8_t DisplayController::getPageCount() const
{
    return PAGE_COUNT;
}