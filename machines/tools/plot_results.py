"""Plots the CSV logs of the simulator runs and prints the numbers quoted in the READMEs."""
import os
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
os.chdir(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
plt.rcParams.update({"axes.grid": True, "grid.alpha": .3, "axes.spines.top": False, "axes.spines.right": False, "savefig.dpi": 130, "savefig.bbox": "tight"})
rd = lambda f: np.genfromtxt(f, delimiter=",", names=True, invalid_raise=False)
def out(fig, f): fig.savefig(f); plt.close(fig)

d = rd("01-cpp-pid-library/results/windup.csv"); fig, ax = plt.subplots(figsize=(7, 3.6))
ax.plot(d["t"], d["y_no_aw"], label="no anti-windup"); ax.plot(d["t"], d["y_aw"], label="back-calculation"); ax.axhline(1, color="k", ls="--", lw=.8)
ax.set(xlabel="time [s]", ylabel="output", title="Step response with a saturated actuator"); ax.legend(); out(fig, "01-cpp-pid-library/results/windup.png")

m = [l.rstrip() for l in open("02-cpp-path-planner/maps/workshop.txt")]; occ = np.array([[c == "#" for c in r] for r in m])
a, s = rd("02-cpp-path-planner/results/workshop_astar.csv"), rd("02-cpp-path-planner/results/workshop_smooth.csv"); fig, ax = plt.subplots(figsize=(8, 5))
ax.imshow(occ, cmap="Greys", vmin=0, vmax=1.4); ax.plot(a["x"], a["y"], ".", ms=4, label="A* path"); ax.plot(s["x"], s["y"], "-o", ms=4, color="tab:red", label="smoothed")
ax.grid(False); ax.legend(loc="lower right"); ax.set_title("A* on an 80 x 50 map, obstacles inflated by the robot radius"); out(fig, "02-cpp-path-planner/results/path.png")

d = rd("04-stm32-freertos-motor/results/qemu_run.csv"); d = d[d["t_ms"] < 3400]; t = d["t_ms"] / 1e3; w = d["speed_mrad_s"] / 1e3 * 9.5493; r = d["ref_mrad_s"] / 1e3 * 9.5493
fig, ax = plt.subplots(2, 1, figsize=(8, 5), sharex=True); ax[0].plot(t, r, "k--", lw=.9, label="reference"); ax[0].plot(t, w, label="measured speed"); ax[0].legend(); ax[0].set(ylabel="speed [rpm]", title="FreeRTOS firmware in QEMU: step, 0.25 N m load, reversal")
ax[1].plot(t, d["volt_mV"] / 1e3, color="tab:red"); ax[1].set(xlabel="time [s]", ylabel="voltage [V]"); out(fig, "04-stm32-freertos-motor/results/qemu_run.png")
i0 = np.argmax(r > 1); k = (t > t[i0]) & (t < t[i0] + .95); bad = np.where(abs(w[k] - 150) > 7.5)[0]
ld = (t > t[i0] + 1.0) & (t < t[i0] + 1.75)
print(f"04 step to 150 rpm: overshoot {max(0, w[k].max()/1.5-100):.1f} %, settling (5%) {1e3*(t[k][bad[-1]+1]-t[i0]):.0f} ms, dip under load {150-w[ld].min():.0f} rpm, missed periods {int(d['late'].max())}")

d = rd("05-arduino-vibration-monitor/results/simavr_run.csv"); fig, ax = plt.subplots(figsize=(8, 3.6)); f = d["frame"] * .25
ax.plot(f, d["amp_1x_mg"], "-o", ms=3, label="1x amplitude"); ax.fill_between(f, 0, 210, where=d["alarm"] > 0, color="tab:red", alpha=.12, step="post", label="alarm on"); ax.axvline(7.5, color="k", ls=":", lw=1)
ax.set(xlabel="time [s]", ylabel="amplitude [mg]", title="Unbalance added at 7.5 s", ylim=(0, 210)); ax.legend(loc="center left"); out(fig, "05-arduino-vibration-monitor/results/alarm.png")
print(f"05 healthy {d['amp_1x_mg'][:30].mean():.1f} mg (true 40), faulty {d['amp_1x_mg'][30:].mean():.1f} mg (true 190), frequency {d['freq_hz'].mean():.2f} Hz (true 49)")

d = rd("06-arduino-thermal-chamber/results/simavr_run.csv"); t = d["t_s"]; T = d["temp"]; sp = d["setpoint"]
fig, ax = plt.subplots(2, 1, figsize=(8, 5), sharex=True); ax[0].plot(t / 60, sp, "k--", lw=.9, label="setpoint"); ax[0].plot(t / 60, T, label="air temperature"); ax[0].legend(); ax[0].set(ylabel="temperature [C]", title="Chamber controller: 40, 50, door open at 25 min, 35 C")
ax[1].plot(t / 60, 100 * d["output"], color="tab:red", lw=.8); ax[1].set(xlabel="time [min]", ylabel="heat + / fan - [%]"); out(fig, "06-arduino-thermal-chamber/results/run.png")
for x0, x1, s0 in ((0, 900, 40), (900, 1500, 50), (1500, 1950, 50), (1950, 2699, 35)):
    k = (t > x0) & (t < x1); e = T[k] - s0; b = np.where(abs(e) > .5)[0]; tail = t[k] > x1 - 150
    print(f"06 {s0} C from {x0} s: max {e.max():+.2f}, min {e.min():+.2f}, inside 0.5 C after {t[k][b[-1]+1]-x0 if len(b) else 0:.0f} s, last 150 s within {abs(e[tail]).max():.2f} C")

d = rd("11-ball-on-plate/results/simavr_run.csv"); c = d["t_s"] > 7; fig, ax = plt.subplots(1, 2, figsize=(10, 4.4)); k = d["t_s"] < 5
ax[0].plot(d["t_s"][k], d["x_mm"][k], label="x"); ax[0].plot(d["t_s"][k], d["y_mm"][k], label="y"); ax[0].legend(); ax[0].set(xlabel="time [s]", ylabel="ball position [mm]", title="Balancing from (60, -40) mm")
ax[1].plot(d["ref_x"][c], d["ref_y"][c], "k--", lw=.9, label="reference"); ax[1].plot(d["x_mm"][c], d["y_mm"][c], lw=1, label="ball"); ax[1].set_aspect("equal"); ax[1].legend(loc="center"); ax[1].set(xlabel="x [mm]", ylabel="y [mm]", title="Circle, 3.9 s per lap"); out(fig, "11-ball-on-plate/results/simavr_run.png")
R = np.hypot(d["x_mm"], d["y_mm"]); b = np.where(R[k] > 3)[0][-1]; e = np.hypot(d["x_mm"] - d["ref_x"], d["y_mm"] - d["ref_y"])[c]
print(f"11 within 3 mm after {d['t_s'][b+1]:.1f} s, circle tracking error RMS {np.sqrt((e**2).mean()):.1f} mm")

d = rd("12-balancing-robot/results/sil_run.csv"); fig, ax = plt.subplots(3, 1, figsize=(8, 7), sharex=True); t = d["t"]
ax[0].plot(t, d["pitch_deg"], label="true"); ax[0].plot(t, d["est_deg"], lw=.9, label="Kalman estimate"); ax[0].legend(); ax[0].set(ylabel="pitch [deg]", title="0.4 N s push at 3 s, drive at 0.25 m/s from 6 to 9 s")
ax[1].plot(t, d["ref_mm"], "k--", lw=.9, label="reference"); ax[1].plot(t, d["pos_mm"], label="position"); ax[1].legend(); ax[1].set(ylabel="position [mm]")
ax[2].plot(t, d["volts"], color="tab:red", lw=.8); ax[2].set(xlabel="time [s]", ylabel="motor [V]"); out(fig, "12-balancing-robot/results/sil_run.png")
k = (t > 3) & (t < 6); print(f"12 push: max pitch {abs(d['pitch_deg'][k]).max():.1f} deg, max travel {abs(d['pos_mm'][k]).max():.0f} mm, peak {abs(d['volts'][k]).max():.1f} V")
