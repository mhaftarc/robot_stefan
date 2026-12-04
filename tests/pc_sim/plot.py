# draws every track (grey) and the path of the robot (blue) from out/*.csv
# run from the repo root after ./sim :  python plot.py
import csv, glob, os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

names = sorted(f[4:-10] for f in glob.glob("out/*_track.csv"))
cols = 3
rows = (len(names) + cols - 1) // cols
fig, axs = plt.subplots(rows, cols, figsize=(5 * cols, 4 * rows))
axs = axs.flatten()

def load(path):
    with open(path) as f:
        r = csv.DictReader(f)
        d = {k: [] for k in r.fieldnames}
        for row in r:
            for k in d:
                d[k].append(float(row[k]))
    return d

for ax, n in zip(axs, names):
    t = load(f"out/{n}_track.csv")
    p = load(f"out/{n}_path.csv")
    ax.plot(t["x"], t["y"], color="0.6", lw=6, solid_capstyle="butt", label="line")
    ax.plot(p["x"], p["y"], color="tab:blue", lw=1.2, label="robot axle")
    ax.set_aspect("equal")
    ax.set_title(n)
    ax.grid(alpha=0.3)
for ax in axs[len(names):]:
    ax.axis("off")
axs[0].legend()
plt.tight_layout()
plt.savefig("out/summary.png", dpi=90)
print("saved out/summary.png")
