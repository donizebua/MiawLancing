import pandas as pd
import matplotlib.pyplot as plt
from matplotlib.widgets import RangeSlider

# ==================================================
# CONFIGURATION
# ==================================================

CSV_FILE = "data_20261103_222346.csv"

X_COLUMN = "time_s"
Y_COLUMN = "rpm"

# Graph title and axis labels
TITLE = "Motor Speed Response"
X_LABEL = "Time (s)"
Y_LABEL = "Speed (RPM)"

# Line appearance
LINE_COLOR = "royalblue"
LINE_STYLE = "-"
LINE_WIDTH = 1.8
MARKER = None
MARKER_SIZE = 4

# Graph appearance
SHOW_GRID = True
GRID_STYLE = "--"
GRID_ALPHA = 0.4

# Initial visible range (None = full range)
X_MIN = None
X_MAX = None


# ==================================================
# LOAD DATA
# ==================================================

data = pd.read_csv(CSV_FILE)

data[X_COLUMN] = pd.to_numeric(data[X_COLUMN])
data[Y_COLUMN] = pd.to_numeric(data[Y_COLUMN])

data = data.dropna(subset=[X_COLUMN, Y_COLUMN])
data = data.sort_values(X_COLUMN)

x = data[X_COLUMN].to_numpy()
y = data[Y_COLUMN].to_numpy()

if len(x) < 2 or x[0] == x[-1]:
    raise ValueError("Data X harus memiliki minimal dua nilai berbeda.")

# Determine initial visible range
x_min = x[0] if X_MIN is None else X_MIN
x_max = x[-1] if X_MAX is None else X_MAX

x_min = max(x_min, x[0])
x_max = min(x_max, x[-1])

if x_min >= x_max:
    raise ValueError("Rentang X tidak valid.")


# ==================================================
# CREATE GRAPH
# ==================================================

fig, ax = plt.subplots(figsize=(11, 6))

plt.subplots_adjust(bottom=0.25)

line, = ax.plot(
    x,
    y,
    color=LINE_COLOR,
    linestyle=LINE_STYLE,
    linewidth=LINE_WIDTH,
    marker=MARKER,
    markersize=MARKER_SIZE
)

ax.set_title(TITLE, fontsize=15, fontweight="bold")
ax.set_xlabel(X_LABEL)
ax.set_ylabel(Y_LABEL)

ax.grid(
    SHOW_GRID,
    linestyle=GRID_STYLE,
    alpha=GRID_ALPHA
)

ax.set_xlim(x_min, x_max)


# ==================================================
# RANGE SLIDER
# ==================================================

slider_ax = fig.add_axes([0.15, 0.09, 0.70, 0.04])

range_slider = RangeSlider(
    ax=slider_ax,
    label="Visible Range",
    valmin=x[0],
    valmax=x[-1],
    valinit=(x_min, x_max)
)


# ==================================================
# UPDATE GRAPH
# ==================================================

def update_graph(val):
    start, end = range_slider.val

    # Select only data within visible range
    mask = (x >= start) & (x <= end)

    x_visible = x[mask]
    y_visible = y[mask]

    line.set_data(x_visible, y_visible)

    ax.set_xlim(start, end)

    # Update Y-axis based on visible data
    if len(y_visible) > 0:
        ax.relim()
        ax.autoscale_view(scalex=False, scaley=True)

    fig.canvas.draw_idle()


range_slider.on_changed(update_graph)

plt.show()
