
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>

// Konfigurasi Wi-Fi
const char* ssid = "Al-Fatih";
const char* password = "Al-Fatih";

// Konfigurasi UDP
WiFiUDP udp;
const unsigned int localPort = 4210;

char incomingPacket[256];

void setup() {
    Serial.begin(115200);

    // Menghubungkan ESP32 ke hotspot
    Serial.println("Connecting to WiFi...");
    WiFi.begin(ssid, password);

    while (WiFi.status() != WL_CONNECTED) {
        delay(500);
        Serial.print(".");
    }

    Serial.println("\nWiFi Connected!");

    // Menampilkan IP ESP32
    Serial.print("ESP32 IP Address: ");
    Serial.println(WiFi.localIP());

    // Memulai UDP Receiver
    if (udp.begin(localPort)) {
        Serial.print("UDP listening on port: ");
        Serial.println(localPort);
    } else {
        Serial.println("UDP initialization failed!");
    }
}

void loop() {
    int packetSize = udp.parsePacket();

    if (packetSize > 0) {
        int len = udp.read(
            incomingPacket,
            sizeof(incomingPacket) - 1
        );

        if (len > 0) {
            incomingPacket[len] = '\0';

            Serial.print("Received: ");
            Serial.println(incomingPacket);
        }
    }
}
