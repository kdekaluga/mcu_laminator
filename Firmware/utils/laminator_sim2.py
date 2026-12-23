"""
Laminator heater simulator.

Fixed time step of exactly 1 second, so energy in J == power in W numerically.

Model:
  * IR lamp (600 W) with slew-rate limited output (inertia).
  * Roller = 8 fixed elements which shift by one position every second.
  * Lamp heats element 1 (10 % of its radiated power) and element 2 (5 %).
  * Every element loses LOSS_COEFF * (T - T_ENV) joules per second.
  * Temperature sensor sits at element 6 (5 seconds after the heater) and has
    its own first-order lag (SENSOR_LAG_S); the controller sees the lagged value.

Plot: 1 px = 1 s on X, PX_PER_DEG px = 1 degree C on Y.
Requires only the standard library (tkinter).
"""

import csv
import os
import sys
import tkinter as tk

# ============================== CONSTANTS ==================================
# --- lamp ---
LAMP_POWER_W = 600.0          # nominal lamp power, W
LAMP_SLEW_PER_S = 0.05        # max change of radiated power per second (fraction of full power)

# --- heat distribution onto the roller ---
HEAT_FRACTION_EL1 = 0.10      # fraction of radiated power absorbed by element 1
HEAT_FRACTION_EL2 = 0.05      # fraction of radiated power absorbed by element 2

# --- roller ---
N_ELEMENTS = 8                # one revolution = 8 s
SENSOR_ELEMENT = 6            # 1-based index of the element under the sensor (5 s after heater)
# Calibrated against heat_table.csv (real laminator). With the lamp power and the
# 10 %/5 % fractions fixed, only these two numbers (and the sensor lag below) are
# identifiable from a temperature log; treat them as "effective" values.
HEAT_CAPACITY_J_PER_K = 17.2  # heat capacity of one element, J/K   (calibrated)
LOSS_COEFF_W_PER_K = 0.058    # loss coefficient per element, W/K     (calibrated)

# --- temperature sensor ---
SENSOR_LAG_S = 10.0           # first-order sensor lag (time constant), s  (calibrated)

# --- environment ---
T_ENV = 25.0                  # ambient temperature, deg C (constant)

# --- simulation ---
SIM_TIME_S = 1000             # simulation length, seconds

# --- default on/off controller ---
SETPOINT = 180.0              # switch off at this temperature
HYSTERESIS = 2.0              # switch on again at SETPOINT - HYSTERESIS

# --- real laminator, for the calibration run:  python laminator_sim.py calib ---
REAL_OFF_TEMP = 164.0         # the real controller switches the heater off at this reading ...
REAL_ON_TEMP = 162.0          # ... and back on at this one
CALIB_SIM_TIME_S = 440        # length of the calibration run, s
REAL_CSV = "heat_table.csv"   # logged data (Time;Temp;Heater), looked for next to this script

# --- plot ---
PX_PER_DEG = 3                # vertical pixels per degree C
PLOT_T_MIN = 0.0              # bottom of the temperature axis, deg C
PLOT_T_MAX = 200.0            # top of the temperature axis, deg C
MARGIN_LEFT = 55
MARGIN_RIGHT = 55
MARGIN_TOP = 20
MARGIN_BOTTOM = 40
# ===========================================================================


# ============================== CONTROLLERS ================================
# A controller is any object with update(measured_temp) -> 0.0 .. 1.0
# (called once per second).

class OnOffController:
    """On until temp >= setpoint, then off until temp <= setpoint - hysteresis."""

    def __init__(self, setpoint=SETPOINT, hysteresis=HYSTERESIS):
        self.setpoint = setpoint
        self.low = setpoint - hysteresis
        self.on = True

    def update(self, temp):
        if self.on and temp >= self.setpoint:
            self.on = False
        elif not self.on and temp <= self.low:
            self.on = True
        return 1.0 if self.on else 0.0


class PIDController:
    """Simple PID with dt = 1 s, output clamping and conditional anti-windup.
    Not used by default - swap it in at the bottom of the file."""

    def __init__(self, kp, ki, kd, setpoint=SETPOINT, out_min=0.0, out_max=1.0):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.setpoint = setpoint
        self.out_min, self.out_max = out_min, out_max
        self.integral = 0.0
        self.prev_error = None

    def update(self, temp):
        error = self.setpoint - temp
        d = 0.0 if self.prev_error is None else error - self.prev_error
        self.prev_error = error
        unclamped = self.kp * (error) + self.ki * (self.integral + error) + self.kd * d
        out = min(self.out_max, max(self.out_min, unclamped))
        # anti-windup: only integrate if not saturated (or if it helps unsaturate)
        if out == unclamped or (unclamped > self.out_max and error < 0) \
                or (unclamped < self.out_min and error > 0):
            self.integral += error
        return out


# ============================== SIMULATION =================================

def simulate(controller, sim_time=SIM_TIME_S):
    """Run the simulation.
    Returns (true_temps, measured_temps, lamp_power_fraction, commands), where
    true_temps is the real temperature of the element under the sensor and
    measured_temps is what the (lagged) sensor reports to the controller."""
    temps = [T_ENV] * N_ELEMENTS      # temps[0] is the element in front of the heater
    lamp = 0.0                        # actual radiated power, fraction of full (0..1)

    true_log, meas_log, lamp_log, cmd_log = [], [], [], []
    sensor_idx = SENSOR_ELEMENT - 1
    measured = T_ENV                  # sensor reading (lags behind the real temperature)

    rotate_speed = 1.0
    rotate_pos = 0.0
    for _ in range(sim_time):
        cmd = min(1.0, max(0.0, controller.update(measured)))

        # lamp inertia: move toward command by at most LAMP_SLEW_PER_S
        if cmd > lamp:
            lamp = min(cmd, lamp + LAMP_SLEW_PER_S)
        else:
            lamp = max(cmd, lamp - LAMP_SLEW_PER_S)

        radiated = LAMP_POWER_W * lamp          # W == J per 1 s step
        temps[0] += radiated * HEAT_FRACTION_EL1 / HEAT_CAPACITY_J_PER_K
        temps[1] += radiated * HEAT_FRACTION_EL2 / HEAT_CAPACITY_J_PER_K

        # losses to environment
        for i in range(N_ELEMENTS):
            temps[i] -= LOSS_COEFF_W_PER_K * (temps[i] - T_ENV) / HEAT_CAPACITY_J_PER_K

        # rotate roller: 1st -> 2nd, ..., 8th -> 1st
        rotate_pos += rotate_speed
        if rotate_pos >= 1.0:
            rotate_pos -= 1.0
            temps = [temps[-1]] + temps[:-1]

        # sensor lag: first-order filter, dt = 1 s
        measured += (temps[sensor_idx] - measured) / SENSOR_LAG_S

        true_log.append(temps[sensor_idx])
        meas_log.append(measured)
        lamp_log.append(lamp)
        cmd_log.append(cmd)

    return true_log, meas_log, lamp_log, cmd_log


# ================================ PLOTTING =================================

def show_plot(true_temp, measured, lamp, title,
              setpoint=SETPOINT, low=SETPOINT - HYSTERESIS, overlay=None):
    """overlay: optional list of (time_s, temp_C) real measurements drawn as black dots."""
    n = len(measured)
    plot_w = n                                              # 1 px per second
    plot_h = int((PLOT_T_MAX - PLOT_T_MIN) * PX_PER_DEG)    # PX_PER_DEG px per degree
    width = MARGIN_LEFT + plot_w + MARGIN_RIGHT
    height = MARGIN_TOP + plot_h + MARGIN_BOTTOM

    root = tk.Tk()
    root.title(title)
    canvas = tk.Canvas(root, width=width, height=height, bg="white", highlightthickness=0)
    canvas.pack()

    def x_of(t):
        return MARGIN_LEFT + t

    def y_of(temp):
        return MARGIN_TOP + plot_h - (temp - PLOT_T_MIN) * PX_PER_DEG

    def y_of_pct(p):  # lamp power 0..100 % mapped to full plot height
        return MARGIN_TOP + plot_h - p / 100.0 * plot_h

    # grid + temperature labels (left)
    t = PLOT_T_MIN
    while t <= PLOT_T_MAX + 1e-9:
        y = y_of(t)
        major = int(t) % 20 == 0
        canvas.create_line(MARGIN_LEFT, y, MARGIN_LEFT + plot_w, y,
                           fill="#cccccc" if major else "#eeeeee")
        if major:
            canvas.create_text(MARGIN_LEFT - 6, y, text=f"{int(t)}", anchor="e", fill="#aa0000")
        t += 10
    canvas.create_text(MARGIN_LEFT - 6, MARGIN_TOP - 10, text="\u00b0C", anchor="e", fill="#aa0000")

    # lamp power labels (right)
    for p in range(0, 101, 20):
        canvas.create_text(MARGIN_LEFT + plot_w + 6, y_of_pct(p), text=f"{p}%",
                           anchor="w", fill="#cc7700")

    # time grid + labels
    for s in range(0, n + 1, 100):
        x = x_of(s)
        canvas.create_line(x, MARGIN_TOP, x, MARGIN_TOP + plot_h, fill="#cccccc")
        canvas.create_text(x, MARGIN_TOP + plot_h + 14, text=f"{s}", fill="black")
    canvas.create_text(MARGIN_LEFT + plot_w / 2, MARGIN_TOP + plot_h + 30,
                       text="time, s", fill="black")

    # axes frame
    canvas.create_rectangle(MARGIN_LEFT, MARGIN_TOP, MARGIN_LEFT + plot_w,
                            MARGIN_TOP + plot_h, outline="black")

    # setpoint and hysteresis lines
    canvas.create_line(MARGIN_LEFT, y_of(setpoint), MARGIN_LEFT + plot_w, y_of(setpoint),
                       fill="#0066cc", dash=(4, 4))
    canvas.create_line(MARGIN_LEFT, y_of(low), MARGIN_LEFT + plot_w, y_of(low),
                       fill="#66aaee", dash=(2, 4))

    # lamp power trace (right axis)
    pts = []
    for i, p in enumerate(lamp):
        pts += [x_of(i + 1), y_of_pct(p * 100.0)]
    if len(pts) >= 4:
        canvas.create_line(*pts, fill="#ee9900")

    # real temperature of the element under the sensor (left axis)
    pts = []
    for i, tv in enumerate(true_temp):
        tv = min(max(tv, PLOT_T_MIN), PLOT_T_MAX)
        pts += [x_of(i + 1), y_of(tv)]
#    if len(pts) >= 4:
#        canvas.create_line(*pts, fill="#888888", width=1)

    # sensor reading = what the controller sees (left axis)
    pts = []
    for i, tv in enumerate(measured):
        tv = min(max(tv, PLOT_T_MIN), PLOT_T_MAX)
        pts += [x_of(i + 1), y_of(tv)]
    if len(pts) >= 4:
        canvas.create_line(*pts, fill="#dd0000", width=1)

    # real measurements (calibration run)
    if overlay:
        for ts, tv in overlay:
            if ts <= n:
                canvas.create_oval(x_of(ts) - 3, y_of(tv) - 3, x_of(ts) + 3, y_of(tv) + 3,
                                   outline="black", fill="black")
        canvas.create_text(MARGIN_LEFT + 10, MARGIN_TOP + 74, anchor="w", fill="black",
                           text="real laminator log (heat_table.csv)")

    # legend
    canvas.create_text(MARGIN_LEFT + 10, MARGIN_TOP + 10, anchor="w", fill="#dd0000",
                       text="sensor reading seen by controller (left axis, 3 px/\u00b0C)")
    canvas.create_text(MARGIN_LEFT + 10, MARGIN_TOP + 26, anchor="w", fill="#888888",
                       text="real temperature of element 6 (left axis)")
    canvas.create_text(MARGIN_LEFT + 10, MARGIN_TOP + 42, anchor="w", fill="#ee9900",
                       text="lamp radiated power (right axis)")
    canvas.create_text(MARGIN_LEFT + 10, MARGIN_TOP + 58, anchor="w", fill="#0066cc",
                       text=f"off at {setpoint:g} \u00b0C / on at {low:g} \u00b0C")

    root.mainloop()


# ================================== MAIN ===================================

def load_real_log(path):
    """Read the laminator log (Time;Temp;Heater). Returns [(time_s, temp_C), ...]."""
    with open(path, newline="") as f:
        rows = list(csv.reader(f, delimiter=";"))[1:]
    return [(int(r[0]), float(r[1])) for r in rows if len(r) >= 2]


def switch_times(cmds):
    """Seconds at which the heater command changes: [(t, 'on'/'off'), ...]."""
    out, prev = [], None
    for t, c in enumerate(cmds):
        state = c > 0.5
        if prev is not None and state != prev:
            out.append((t, "on" if state else "off"))
        prev = state
    return out


def run_calibration(csv_path):
    """Replay the real controller (REAL_OFF_TEMP / REAL_ON_TEMP) and overlay the real log."""
    controller = OnOffController(REAL_OFF_TEMP, REAL_OFF_TEMP - REAL_ON_TEMP)
    true_t, meas_t, lamp, cmds = simulate(controller, CALIB_SIM_TIME_S)

    overlay = None
    if os.path.exists(csv_path):
        overlay = load_real_log(csv_path)
        errs = [meas_t[t] - v for t, v in overlay if 0 < t < len(meas_t)]
        rms = (sum(e * e for e in errs) / len(errs)) ** 0.5
        print(f"RMS difference to the real log: {rms:.2f} C over {len(errs)} points")
    else:
        print(f"(real log not found: {csv_path})")

    sw = switch_times(cmds)
    print("Simulated switching:", ", ".join(f"{k} at {t} s" for t, k in sw))
    print("Real laminator:      off at ~390 s, on at ~410 s, off at ~430 s (peak 166 C)")
    t_off = sw[0][0] if sw else 0
    print(f"Simulated peak after first switch-off: {max(meas_t[t_off:]):.1f} C")
    show_plot(true_t, meas_t, lamp, "Calibration: simulation vs real laminator",
              setpoint=REAL_OFF_TEMP, low=REAL_ON_TEMP, overlay=overlay)


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "calib":
        default = os.path.join(os.path.dirname(os.path.abspath(__file__)), REAL_CSV)
        run_calibration(sys.argv[2] if len(sys.argv) > 2 else default)
        sys.exit(0)

    # --- choose the controller here ---
    #controller = OnOffController(SETPOINT, HYSTERESIS)
    # controller = PIDController(kp=0.05, ki=0.001, kd=0.5)
    # Good for 1x
    #controller = PIDController(kp=0.1, ki=0.003, kd=0.0)
    controller = PIDController(kp=0.1, ki=0.003, kd=0.0)

    true_t, meas_t, lamp, cmds = simulate(controller)

    t_reach = next((i for i, v in enumerate(true_t) if v >= SETPOINT), None)
    print(f"Reached {SETPOINT:g} C (real) at: {t_reach} s")
    if t_reach is not None:
        print(f"Max real temperature after that: {max(true_t[t_reach:]):.1f} C "
              f"(overshoot {max(true_t[t_reach:]) - SETPOINT:.1f} C)")
    tail = true_t[SIM_TIME_S * 2 // 3:]
    print(f"Real temperature range in the last third: {min(tail):.1f} .. {max(tail):.1f} C")
    show_plot(true_t, meas_t, lamp, f"Laminator heater simulation ({type(controller).__name__})")
