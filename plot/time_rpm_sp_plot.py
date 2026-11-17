
import pandas as pd
import matplotlib.pyplot as plt

# ==============================
# CONFIGURATION
# ==============================

CSV_FILE = "data_20261104_042714.csv"

X_COLUMN = "time_s"
Y_COLUMN = "rpm"
SP_COLUMN = "sp"

TITLE = "PID Motor Speed Response"
X_LABEL = "Time (s)"
Y_LABEL = "Speed (RPM)"

RPM_COLOR = "royalblue"
SP_COLOR = "red"

RPM_STYLE = "-"
SP_STYLE = "--"

LINE_WIDTH = 1.5
SHOW_GRID = True

# ==============================
# LOAD DATA
# ==============================

data = pd.read_csv(CSV_FILE)

# Convert columns to numeric
for column in [X_COLUMN, Y_COLUMN, SP_COLUMN]:
    data[column] = pd.to_numeric(data[column], errors="coerce")

data = data.dropna(subset=[X_COLUMN, Y_COLUMN, SP_COLUMN])
data = data.sort_values(by=X_COLUMN)

# ==============================
# PLOT
# ==============================

fig, ax = plt.subplots(figsize=(12, 6))

# Actual RPM
ax.plot(
    data[X_COLUMN],
    data[Y_COLUMN],
    color=RPM_COLOR,
    linestyle=RPM_STYLE,
    linewidth=LINE_WIDTH,
    label="Actual RPM"
)

# Setpoint
ax.plot(
    data[X_COLUMN],
    data[SP_COLUMN],
    color=SP_COLOR,
    linestyle=SP_STYLE,
    linewidth=LINE_WIDTH,
    label="Setpoint"
)

# ==============================
# GRAPH CONFIGURATION
# ==============================

ax.set_title(TITLE)
ax.set_xlabel(X_LABEL)
ax.set_ylabel(Y_LABEL)

if SHOW_GRID:
    ax.grid(True, linestyle="--", alpha=0.4)

ax.legend()
ax.margins(x=0.01)

plt.tight_layout()
plt.show()
