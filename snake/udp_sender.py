import socket

# Konfigurasi ESP32
ESP32_IP = "10.132.133.252"  # Ganti sesuai IP ESP32
ESP32_PORT = 4210

# Membuat UDP socket
sock = socket.socket(
    socket.AF_INET,
    socket.SOCK_DGRAM
)

print("UDP Sender Ready")
print("HELP    : Tampilkan perintah")
print("Ketik 'exit' untuk keluar")

while True:
    command = input("Command: ")

    if command.lower() == "exit":
        break

    if command.lower() == "help":
        print("")
        print("Commands:")
        print("ON      : Aktifkan kontrol balancing")
        print("OFF     : Matikan balancing (motor berhenti)")
        print("L<pwm>  : Tes motor kiri, -255..255 (hanya saat OFF)")
        print("R<pwm>  : Tes motor kanan, -255..255 (hanya saat OFF)")
        print("NEXT    : Halaman OLED berikutnya")
        print("PAGE <n> : Pilih halaman OLED")
        print("HELP    : Tampilkan perintah")
        print("")

    sock.sendto(
        command.encode("utf-8"),
        (ESP32_IP, ESP32_PORT)
    )

    print("Sent:", command)

sock.close()