import socket

# Konfigurasi ESP32
ESP32_IP = "192.168.100.195"  # Ganti sesuai IP ESP32
ESP32_PORT = 4210

# Membuat UDP socket
sock = socket.socket(
    socket.AF_INET,
    socket.SOCK_DGRAM
)

print("UDP Sender Ready")
print("Ketik 'exit' untuk keluar")

while True:
    command = input("Command: ")

    if command.lower() == "exit":
        break

    sock.sendto(
        command.encode("utf-8"),
        (ESP32_IP, ESP32_PORT)
    )

    print("Sent:", command)

sock.close()