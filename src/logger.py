import time
import numpy as np
import serial

PORT  = "COM4"        # your LaunchPad's COM port
BAUD  = 115200
N     = 10000         # lines to record (about 50 s at ~200 lines/s)
FILE  = "still.csv"
NAMES = ["phi_acc", "theta_acc", "gx", "gy", "gz"]

# ---------------- 1. record ----------------
rows = []
with serial.Serial(PORT, BAUD, timeout=2) as port:
    port.reset_input_buffer()
    port.readline()                                   # drop a half-received first line
    t0 = time.time()
    while len(rows) < N:
        line = port.readline().decode(errors="ignore").strip()
        parts = line.split(",")
        if len(parts) not in (5, 6):                  # 5 = z only, 6 = z + temperature
            continue
        try:
            rows.append([int(p) for p in parts])
        except ValueError:                            # garbled line
            continue
        if len(rows) % 1000 == 0:
            print(f"{len(rows)} / {N} lines")
    rate = len(rows) / (time.time() - t0)

data = np.array(rows, dtype=float)
np.savetxt(FILE, data, delimiter=",", fmt="%d")
print(f"\nsaved {len(rows)} lines to {FILE}  (~{rate:.0f} lines/s)\n")

# ---------------- 2. compute Q ----------------
z = data[:, :5] / 1e6                                 # back to rad and rad/s
mean = z.mean(axis=0)
var  = z.var(axis=0)

print(f"{'':10s} {'mean':>12s} {'std':>12s} {'variance':>12s}")
for n, m, v in zip(NAMES, mean, var):
    print(f"{n:10s} {m:12.6f} {np.sqrt(v):12.3e} {v:12.3e}")

print("\nCorrelation between columns (off-diagonals near 0 mean Q can be diagonal):")
print(np.round(np.corrcoef(z.T), 2))

if data.shape[1] == 6:
    t = data[:, 5] / 100.0
    print(f"\ntemperature: {t.min():.2f} to {t.max():.2f} °C")

print("\nQ diagonal for your C code (order: phi_acc, theta_acc, gx, gy, gz):")
print("{ " + ", ".join(f"{v:.3e}f" for v in var) + " }")

# ---------------- 3. plot, to check for drift ----------------
import matplotlib.pyplot as plt
fig, ax = plt.subplots(len(NAMES), 1, sharex=True, figsize=(9, 8))
for i, n in enumerate(NAMES):
    ax[i].plot(z[:, i], lw=0.5)
    ax[i].set_ylabel(n)
ax[-1].set_xlabel("sample")
plt.tight_layout()
plt.show()