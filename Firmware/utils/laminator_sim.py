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

Plot: 1 px = 1 s on X, PX_PER_DEG px = 3 degree C on Y.
Requires only the standard library (tkinter).
"""

import tkinter as tk

# ============================== CONSTANTS ==================================
# --- lamp ---
LAMP_POWER_W = 500.0          # nominal lamp power, W
LAMP_SLEW_PER_S = 0.05        # max change of radiated power per second (fraction of full power)

# --- heat distribution onto the roller ---
HEAT_FRACTION_EL1 = 0.10      # fraction of radiated power absorbed by element 1
HEAT_FRACTION_EL2 = 0.05      # fraction of radiated power absorbed by element 2

# --- roller ---
N_ELEMENTS = 8                # one revolution = 8 s
SENSOR_ELEMENT = 6            # 1-based index of the element under the sensor (5 s after heater)
HEAT_CAPACITY_J_PER_K = 25.0  # heat capacity of one element, J/K
LOSS_COEFF_W_PER_K = 0.02     # radiation/convection loss coefficient per element, W/K

# --- temperature sensor ---
SENSOR_LAG_S = 5.0            # first-order thermal lag (time constant) of the sensor, s

# --- environment ---
T_ENV = 25.0                  # ambient temperature, deg C (constant)

# --- simulation ---
SIM_TIME_S = 600             # simulation length, seconds

# --- default on/off controller ---
SETPOINT = 164.0              # switch off at this temperature
HYSTERESIS = 2.0              # switch on again at SETPOINT - HYSTERESIS

# --- plot ---
PX_PER_DEG = 3                # vertical pixels per degree C
PLOT_T_MIN = 0.0              # bottom of the temperature axis, deg C
PLOT_T_MAX = 225.0            # top of the temperature axis, deg C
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

        unclamped = self.kp * error + self.ki * (self.integral + error) + self.kd * d
        out = min(self.out_max, max(self.out_min, unclamped))
        # anti-windup: only integrate if not saturated (or if it helps unsaturate)
        if out == unclamped or (unclamped > self.out_max and error < 0) or (unclamped < self.out_min and error > 0):
            self.integral += error
        else:
            self.integral = 0.0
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
        temps = [temps[-1]] + temps[:-1]

        # sensor lag: first-order filter, dt = 1 s
        measured += (temps[sensor_idx] - measured) / SENSOR_LAG_S

        true_log.append(temps[sensor_idx])
        meas_log.append(measured)
        lamp_log.append(lamp)
        cmd_log.append(cmd)

    return true_log, meas_log, lamp_log, cmd_log


# ================================ PLOTTING =================================

def show_plot(true_temp, measured, lamp, title):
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
    canvas.create_line(MARGIN_LEFT, y_of(SETPOINT), MARGIN_LEFT + plot_w, y_of(SETPOINT),
                       fill="#0066cc", dash=(4, 4))
    canvas.create_line(MARGIN_LEFT, y_of(SETPOINT - HYSTERESIS),
                       MARGIN_LEFT + plot_w, y_of(SETPOINT - HYSTERESIS),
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
    if len(pts) >= 4:
        canvas.create_line(*pts, fill="#888888", width=1)

    # sensor reading = what the controller sees (left axis)
    pts = []
    for i, tv in enumerate(measured):
        tv = min(max(tv, PLOT_T_MIN), PLOT_T_MAX)
        pts += [x_of(i + 1), y_of(tv)]
    if len(pts) >= 4:
        canvas.create_line(*pts, fill="#dd0000", width=1)

    # legend
    canvas.create_text(MARGIN_LEFT + 10, MARGIN_TOP + 10, anchor="w", fill="#dd0000",
                       text="sensor reading seen by controller (left axis, 3 px/\u00b0C)")
    canvas.create_text(MARGIN_LEFT + 10, MARGIN_TOP + 26, anchor="w", fill="#888888",
                       text="real temperature of element 6 (left axis)")
    canvas.create_text(MARGIN_LEFT + 10, MARGIN_TOP + 42, anchor="w", fill="#ee9900",
                       text="lamp radiated power (right axis)")
    canvas.create_text(MARGIN_LEFT + 10, MARGIN_TOP + 58, anchor="w", fill="#0066cc",
                       text=f"setpoint {SETPOINT:g} \u00b0C / {SETPOINT - HYSTERESIS:g} \u00b0C")

    root.mainloop()


# ================================== MAIN ===================================

if __name__ == "__main__":
    # --- choose the controller here ---
    controller = OnOffController(SETPOINT, HYSTERESIS)
    #controller = PIDController(kp=0.1, ki=0.001, kd=-0.05)
    #controller = PIDController(kp=0.1, ki=0.001, kd=0.0)

    true_t, meas_t, lamp, cmds = simulate(controller)

    t_reach = next((i for i, v in enumerate(true_t) if v >= SETPOINT), None)
    print(f"Reached {SETPOINT:g} C (real) at: {t_reach} s")
    if t_reach is not None:
        print(f"Max real temperature after that: {max(true_t[t_reach:]):.1f} C "
              f"(overshoot {max(true_t[t_reach:]) - SETPOINT:.1f} C)")
    tail = true_t[SIM_TIME_S * 2 // 3:]
    print(f"Real temperature range in the last third: {min(tail):.1f} .. {max(tail):.1f} C")
    show_plot(true_t, meas_t, lamp, f"Laminator heater simulation ({type(controller).__name__})")
