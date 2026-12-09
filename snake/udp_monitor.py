
import socket
import os

HOST = "0.0.0.0"
PORT = 4211

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind((HOST, PORT))

# Bersihkan terminal
os.system("clear")

print("TWABR UDP Monitor")
print(f"Listening on port {PORT}")
print("=" * 120, flush=True)
print(f"{'u (Nm)':>10} {'Angle (deg)' :>13} {'PWM R':>8} {'PWM L':>8} "
      f"{'x (m)':>10} {'x_dot':>10} "
      f"{'theta':>10} {'theta_dot':>12} {'currrent (mA)':>10}")
print("=" * 120, flush=True)

try:
    while True:
        data, addr = sock.recvfrom(1024)

        try:
            values = data.decode().strip().split(",")

            if len(values) != 9:
                continue

            u, pitch, pwm_r, pwm_l, x, x_dot, theta, theta_dot, current = values

            line = (
                f"{float(u):10.5f} "
                f"{float(pitch):11.3f} "
                f"{int(pwm_r):8d} "
                f"{int(pwm_l):8d} "
                f"{float(x):13.5f} "
                f"{float(x_dot):10.5f} "
                f"{float(theta):10.5f} "
                f"{float(theta_dot):10.5f}"
                f"{float(current):10.1f}"
            )

            # Kembali ke baris data pertama, hapus baris lama
            print("\033[7;1H\033[J", end="")

            print(line, flush=True)

        except (ValueError, UnicodeDecodeError):
            continue

except KeyboardInterrupt:
    print("\nMonitor stopped.")

finally:
    sock.close()
