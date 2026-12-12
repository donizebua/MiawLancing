import numpy as np
import matplotlib.pyplot as plt
import signal
import sys

# Restore default SIGINT → OS kills process instantly on Ctrl+C
signal.signal(signal.SIGINT, signal.SIG_DFL)

# Parameter sistem kontinu
tau = 0.5
K = 1.0
Ts = 0.001
a = -1 / tau
b = K / tau

# Waktu simulasi
t_end = 3.0
t_cont = np.linspace(0, t_end, 1000)
t_disc = np.arange(0, t_end + Ts, Ts)

# Input step: u(t) = 1
u = 1.0

# Solusi eksak sistem kontinu
x_cont = K * u * (1 - np.exp(-t_cont / tau))

# Diskretisasi ZOH
Ad = np.exp(a * Ts)
Bd = (b / a) * (Ad - 1)

x_zoh = np.zeros(len(t_disc))
for k in range(len(t_disc) - 1):
    x_zoh[k+1] = Ad * x_zoh[k] + Bd * u

# Forward Euler
Ae = 1 + a * Ts
Be = b * Ts

x_euler = np.zeros(len(t_disc))
for k in range(len(t_disc) - 1):
    x_euler[k+1] = Ae * x_euler[k] + Be * u

# Plot
plt.figure(figsize=(11, 6))
plt.plot(t_cont, x_cont, label="Continuous (exact)")
plt.step(t_disc, x_zoh, where="post", label="ZOH reconstruction", alpha=0.5)
plt.plot(t_disc, x_zoh, "o", label="ZOH samples")
plt.plot(t_disc, x_euler, "s--", label="Forward Euler")
plt.xlabel("Time (s)")
plt.ylabel("Motor speed (normalized)")
plt.title("Continuous vs Discrete System")
plt.grid(True)
plt.legend()
plt.tight_layout()

plt.show()
print("Done.")