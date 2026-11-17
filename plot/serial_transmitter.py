
import serial
import csv
import time
from datetime import datetime

# ==========================================
# CONFIGURATION
# ==========================================

SERIAL_PORT = "/dev/ttyACM0"
BAUDRATE = 115200

OUTPUT_FILE = (
    "data_" +
    datetime.now().strftime("%Y%m%d_%H%M%S") +
    ".csv"
)


# ==========================================
# SERIAL LOGGER
# ==========================================

def main():

    print("Connecting to Arduino...")

    ser = serial.Serial(
        SERIAL_PORT,
        BAUDRATE,
        timeout=1
    )

    # Arduino Uno biasanya reset saat serial dibuka
    time.sleep(2)
    ser.reset_input_buffer()

    print("Connected!")
    print("Recording:", OUTPUT_FILE)
    print("Press CTRL+C to stop.\n")

    with open(OUTPUT_FILE, "w", newline="") as file:

        writer = csv.writer(file)

        # CSV header
        writer.writerow([
            "time_s",
            "sp",
            "rpm",
            "err",
            "pwm"
        ])

        try:
            while True:

                line = ser.readline().decode(
                    "utf-8",
                    errors="ignore"
                ).strip()

                if not line:
                    continue

                # Only accept telemetry data
                if not line.startswith("DATA,"):
                    continue

                try:
                    parts = line.split(",")

                    if len(parts) != 6:
                        continue

                    time_ms = int(parts[1])
                    sp = float(parts[2])
                    rpm = float(parts[3])
                    err = float(parts[4])
                    pwm = float(parts[5])

                    time_s = time_ms / 1000.0

                    # Write CSV
                    writer.writerow([
                        time_s,
                        sp,
                        rpm,
                        err,
                        pwm
                    ])

                    file.flush()

                    print(
                        f"Time: {time_s:.2f} s | "
                        f"Setpoint: {sp:.2f} | "
                        f"RPM: {rpm:.2f}"
                        f"ERROR: {err:.2f}"
                        f"PWM: {pwm:.2f}"
                    )

                except ValueError:
                    continue

        except KeyboardInterrupt:
            print("\nRecording stopped.")

        finally:
            ser.close()
            print("Serial disconnected.")
            print("CSV saved:", OUTPUT_FILE)


if __name__ == "__main__":
    main()
