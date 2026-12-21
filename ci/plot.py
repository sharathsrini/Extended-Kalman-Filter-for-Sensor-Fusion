"""Plots the offline EKF run and writes the RMSE table used by the README."""
import sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import pandas as pd

df = pd.read_csv("results/ekf_output.tsv", sep="\t")
rmse = dict(line.split() for line in open("results/rmse.txt") if line.strip())
lid, rad = df[df.sensor == "L"], df[df.sensor == "R"]

fig, ax = plt.subplots(figsize=(8, 5), dpi=140)
fig.patch.set_facecolor("#0d1117"); ax.set_facecolor("#0d1117")
ax.plot(df.gt_px, df.gt_py, color="#8b949e", lw=2, label="ground truth")
ax.scatter(lid.meas_px, lid.meas_py, s=8, color="#58a6ff", alpha=.6, label="lidar")
ax.scatter(rad.meas_px, rad.meas_py, s=8, color="#f0883e", alpha=.6, label="radar")
ax.plot(df.est_px, df.est_py, color="#3fb950", lw=1.6, label="EKF estimate")
ax.set_xlabel("x (m)", color="#c9d1d9"); ax.set_ylabel("y (m)", color="#c9d1d9")
ax.tick_params(colors="#8b949e")
for s in ax.spines.values(): s.set_color("#30363d")
ax.set_title(f"RMSE  px {float(rmse['rmse_px']):.3f}  py {float(rmse['rmse_py']):.3f}  "
             f"vx {float(rmse['rmse_vx']):.3f}  vy {float(rmse['rmse_vy']):.3f}", color="#c9d1d9", fontsize=10)
leg = ax.legend(facecolor="#161b22", edgecolor="#30363d", labelcolor="#c9d1d9", fontsize=8)
fig.tight_layout(); fig.savefig("results/ekf_track.png")

target = {"rmse_px": .11, "rmse_py": .11, "rmse_vx": .52, "rmse_vy": .52}
with open("results/summary.md", "w") as f:
    f.write("| State | RMSE | Target |\n|---|---|---|\n")
    for k, lab in [("rmse_px", "px"), ("rmse_py", "py"), ("rmse_vx", "vx"), ("rmse_vy", "vy")]:
        f.write(f"| {lab} | {float(rmse[k]):.4f} | < {target[k]} |\n")
fail = [k for k in target if float(rmse[k]) >= target[k]]
sys.exit(1 if fail else 0)
