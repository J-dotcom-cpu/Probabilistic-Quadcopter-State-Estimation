"""
live_plot.py - live roll / pitch / yaw from the TM4C123 + MPU-6500 over UART.

Reads the same lines logger.py reads:
    phi_acc, theta_acc, gx, gy, gz [, temp]      (rad and rad/s x 1e6, temp x 100)
and turns them into attitude on the PC:
    roll, pitch : complementary filter (gyro short-term, accelerometer long-term)
    yaw         : gyro only (no magnetometer), so it drifts slowly - press Z to re-zero it
If the board instead sends three numbers per line (roll, pitch, yaw in rad x 1e6,
e.g. straight from the on-board Kalman filter), those are plotted as they are.

Keep the board still for the first CAL_S seconds: that is when the gyro bias is measured.
Close VS Code's serial monitor first - only one program can hold the COM port at a time.

Run:  py -3.11 src/live_plot.py
"""
import math
import sys
import threading
import time
from collections import deque

import numpy as np
import serial
import matplotlib.pyplot as plt

PORT     = "COM4"        # your LaunchPad's COM port
BAUD     = 115200
WINDOW_S = 10.0          # seconds of history on screen
CAL_S    = 2.0           # still period at start-up, used to measure the gyro bias
TAU      = 0.5           # complementary-filter time constant [s]; larger = trust the gyro longer
SAVE     = None          # e.g. "attitude.csv" to also record t, roll, pitch, yaw [deg]

DEG = 180.0 / math.pi

# chart colours: categorical slots 1-3, plus recessive ink / grid
COLORS  = ("#2a78d6", "#eb6834", "#1baf7a")
SURFACE = "#fcfcfb"
INK     = "#0b0b0b"
INK2    = "#52514e"
MUTED   = "#898781"
GRID    = "#e1e0d9"
AXIS    = "#c3c2b7"


def wrap(a):
    """Angle to (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def parse(raw):
    """One UART line -> list of floats in rad / rad/s, or None if it is not a full line."""
    parts = raw.decode(errors="ignore").strip().split(",")
    if len(parts) not in (3, 5, 6):            # 3 = roll,pitch,yaw   5/6 = raw z (+ temperature)
        return None
    try:
        vals = [int(p) for p in parts]
    except ValueError:                          # garbled line
        return None
    return [v / 1e6 for v in vals[:5]]          # temperature column dropped


class Attitude:
    """Roll / pitch / yaw from z = (phi_acc, theta_acc, gx, gy, gz) in rad and rad/s."""

    def __init__(self, tau=TAU):
        self.tau = tau
        self.bias = (0.0, 0.0, 0.0)
        self.roll = self.pitch = self.yaw = 0.0

    def calibrate(self, samples):
        """Still period: start angles from the accelerometer, gyro bias from the gyro.
        Median rather than mean, so a bump during calibration does not skew the bias."""
        mid = np.median(np.asarray(samples), axis=0)
        self.roll, self.pitch, self.yaw = float(mid[0]), float(mid[1]), 0.0
        self.bias = tuple(float(b) for b in mid[2:5])

    def step(self, z, dt):
        p = z[2] - self.bias[0]
        q = z[3] - self.bias[1]
        r = z[4] - self.bias[2]

        # body rates -> Euler-angle rates (Z-Y-X order, same as the atan2 formulas in main.c)
        sphi, cphi = math.sin(self.roll), math.cos(self.roll)
        cth = max(math.cos(self.pitch), 1e-3)            # guard against pitch = +/-90 deg
        tth = math.sin(self.pitch) / cth
        roll_dot  = p + (q * sphi + r * cphi) * tth
        pitch_dot = q * cphi - r * sphi
        yaw_dot   = (q * sphi + r * cphi) / cth

        # gyro prediction, then pull gently towards the accelerometer angle
        a = self.tau / (self.tau + dt)
        roll_g  = self.roll + roll_dot * dt
        pitch_g = self.pitch + pitch_dot * dt
        self.roll  = wrap(roll_g + (1.0 - a) * wrap(z[0] - roll_g))
        self.pitch = pitch_g + (1.0 - a) * (z[1] - pitch_g)
        self.yaw  += yaw_dot * dt


class Reader(threading.Thread):
    """Reads the port in the background and keeps the last WINDOW_S seconds of angles [deg]."""

    def __init__(self, port, save=None):
        super().__init__(daemon=True)
        self.port = port
        self.lock = threading.Lock()
        n = int(WINDOW_S * 1000)                 # room for up to 1 kHz
        self.t, self.roll, self.pitch, self.yaw = (deque(maxlen=n) for _ in range(4))
        self.rate = 0.0                          # measured lines per second
        self.status = "calibrating"
        self.last_rx = time.time()
        self.running = True
        self.yaw_offset = 0.0
        self._zero_yaw = False
        self.out = open(save, "w") if save else None
        if self.out:
            self.out.write("t_s,roll_deg,pitch_deg,yaw_deg\n")

    def zero_yaw(self):
        self._zero_yaw = True

    def stop(self):
        self.running = False
        self.join(timeout=2)
        self.port.close()
        if self.out:
            self.out.close()

    def run(self):
        att = Attitude()
        cal, t_cal0 = [], time.time()
        n_win, t_win0 = 0, time.time()
        t = 0.0

        self.port.reset_input_buffer()
        self.port.readline()                     # drop a half-received first line
        while self.running:
            try:
                raw = self.port.readline()
            except serial.SerialException:
                self.status = "port lost"
                break
            z = parse(raw)
            if z is None:
                continue

            now = time.time()
            self.last_rx = now
            n_win += 1
            if now - t_win0 >= 1.0:              # refresh the line-rate estimate once a second
                measured = n_win / (now - t_win0)
                self.rate = measured if self.rate == 0 else 0.7 * self.rate + 0.3 * measured
                n_win, t_win0 = 0, now

            if len(z) == 3:                      # board already sends roll, pitch, yaw
                self.status = "live"
                roll, pitch, yaw = z
            else:
                if self.status == "calibrating":
                    cal.append(z)
                    if now - t_cal0 >= CAL_S:
                        att.calibrate(cal)
                        self.rate = len(cal) / (now - t_cal0)
                        n_win, t_win0 = 0, now
                        self.status = "live"
                        bx, by, bz = (b * DEG for b in att.bias)
                        print(f"calibrated on {len(cal)} lines (~{self.rate:.0f} lines/s); "
                              f"gyro bias [deg/s]: x {bx:+.3f}  y {by:+.3f}  z {bz:+.3f}")
                    continue
                att.step(z, 1.0 / self.rate)
                roll, pitch, yaw = att.roll, att.pitch, att.yaw

            if self._zero_yaw:
                self.yaw_offset, self._zero_yaw = yaw, False

            t += 1.0 / self.rate if self.rate else 0.005
            row = (t, roll * DEG, pitch * DEG, (yaw - self.yaw_offset) * DEG)
            with self.lock:
                self.t.append(row[0])
                self.roll.append(row[1])
                self.pitch.append(row[2])
                self.yaw.append(row[3])
            if self.out:
                self.out.write("%.4f,%.3f,%.3f,%.3f\n" % row)


def fit_ylim(ax, y, step=10.0, min_span=20.0):
    """Snap to 10-degree steps; grow at once, shrink only when the view is twice too big."""
    lo, hi = float(y.min()), float(y.max())
    pad = max(2.0, 0.1 * (hi - lo))
    lo, hi = lo - pad, hi + pad
    if hi - lo < min_span:
        mid = (lo + hi) / 2
        lo, hi = mid - min_span / 2, mid + min_span / 2
    want = (math.floor(lo / step) * step, math.ceil(hi / step) * step)
    cur = ax.get_ylim()
    if y.min() < cur[0] or y.max() > cur[1] or (want[1] - want[0]) <= (cur[1] - cur[0]) / 2:
        ax.set_ylim(*want)
        return True
    return False


class LivePlot:
    """Three stacked panels. Axes, ticks and labels are drawn once and cached; each frame
    only repaints the lines and readouts (blitting), so it keeps up at ~20 fps."""

    def __init__(self, reader):
        self.reader = reader
        self.fig, self.axes = plt.subplots(3, 1, sharex=True, figsize=(9, 7), facecolor=SURFACE)
        self.fig.canvas.manager.set_window_title("Attitude - live")
        self.lines, self.readouts = [], []
        for ax, name, color in zip(self.axes, ("Roll", "Pitch", "Yaw"), COLORS):
            ax.set_facecolor(SURFACE)
            ax.grid(True, color=GRID, lw=0.6)
            ax.set_axisbelow(True)
            for side in ("top", "right"):
                ax.spines[side].set_visible(False)
            for side in ("left", "bottom"):
                ax.spines[side].set_color(AXIS)
            ax.tick_params(colors=AXIS, labelcolor=MUTED, labelsize=9)
            ax.axhline(0.0, color=AXIS, lw=0.8)
            ax.set_ylabel("deg", color=MUTED, fontsize=9)
            ax.set_title(name, loc="left", color=INK2, fontsize=11, fontweight="bold")
            self.readouts.append(ax.text(1.0, 1.02, "", transform=ax.transAxes, ha="right",
                                         va="bottom", color=INK, fontsize=12, animated=True))
            self.lines.append(ax.plot([], [], color=color, lw=1.5, animated=True)[0])
        self.axes[-1].set_xlim(-WINDOW_S, 0.0)
        self.axes[-1].set_xlabel("time [s]   (0 = now)", color=MUTED, fontsize=9)
        self.status = self.fig.text(0.01, 0.99, "", ha="left", va="top", color=INK2,
                                    fontsize=9, animated=True)
        self.fig.tight_layout(rect=(0, 0, 1, 0.97))
        self.animated = self.lines + self.readouts + [self.status]

        self.bg = None
        canvas = self.fig.canvas
        canvas.mpl_connect("draw_event", self._on_draw)       # after resize / full redraw
        canvas.mpl_connect("key_press_event", self._on_key)
        self.timer = canvas.new_timer(interval=50)            # ~20 fps
        self.timer.add_callback(self.refresh)
        canvas.mpl_connect("close_event", lambda _e: self.timer.stop())

    def _on_draw(self, _event):
        self.bg = self.fig.canvas.copy_from_bbox(self.fig.bbox)
        for a in self.animated:
            self.fig.draw_artist(a)

    def _on_key(self, event):
        if event.key in ("z", "Z"):
            self.reader.zero_yaw()

    def refresh(self):
        r = self.reader
        with r.lock:
            t = np.fromiter(r.t, float)
            ys = [np.fromiter(d, float) for d in (r.roll, r.pitch, r.yaw)]

        if time.time() - r.last_rx > 1.5:
            self.status.set_text(f"No data on {PORT} - is the board running and printing?")
        elif r.status == "calibrating":
            self.status.set_text(f"Calibrating gyro bias - keep the board still ({CAL_S:.0f} s)")
        elif r.status == "port lost":
            self.status.set_text(f"{PORT} disconnected")
        else:
            self.status.set_text(f"{PORT}   {r.rate:.0f} lines/s   press Z to zero yaw")

        rescaled = False
        if len(t) >= 2:
            keep = t >= t[-1] - WINDOW_S
            x = t[keep] - t[-1]
            for ax, line, readout, y in zip(self.axes, self.lines, self.readouts, ys):
                y = y[keep]
                line.set_data(x, y)
                rescaled |= fit_ylim(ax, y)
                readout.set_text(f"{y[-1]:+6.1f}\N{DEGREE SIGN}")

        canvas = self.fig.canvas
        if rescaled or self.bg is None:
            canvas.draw()                    # new tick labels: full redraw, re-caches background
        else:
            canvas.restore_region(self.bg)
            for a in self.animated:
                self.fig.draw_artist(a)
        canvas.blit(self.fig.bbox)
        canvas.flush_events()

    def start(self):
        self.timer.start()


def main():
    try:
        port = serial.Serial(PORT, BAUD, timeout=1)
    except serial.SerialException as e:
        sys.exit(f"Could not open {PORT}: {e}\n"
                 "Close VS Code's serial monitor (or anything else using the port) "
                 "and check the COM number.")

    reader = Reader(port, SAVE)
    reader.start()
    plot = LivePlot(reader)
    plot.start()
    plt.show()
    reader.stop()
    if SAVE:
        print(f"saved {SAVE}")


if __name__ == "__main__":
    main()
