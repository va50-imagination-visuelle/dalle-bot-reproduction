"""Render the reference fork slide trace (ROS log, 20 December 2026)."""
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

directory = Path(__file__).resolve().parent
trace = np.genfromtxt(directory / "data/fork_slide.csv", delimiter=",", names=True)
plt.rcParams.update({"font.size": 9, "pdf.fonttype": 42, "axes.spines.top": False,
                     "axes.spines.right": False})
fig, axes = plt.subplots(1, 2, figsize=(6.3, 2.45), layout="constrained")
for ax, field, ylabel in zip(axes, ("remaining_mm", "remaining_deg"),
                             ("Position error (mm)", "Orientation error (deg)")):
    ax.plot(trace["step"], trace[field], color="#116b87", marker="o",
            markersize=3.5, linewidth=1.5)
    ax.set(xlabel="Slide step", ylabel=ylabel, xlim=(-0.35, 11.35), ylim=(0, None))
    ax.set_xticks(range(0, 12, 2))
    ax.grid(axis="y", alpha=0.25)
fig.savefig(directory / "fork_progress.pdf", bbox_inches="tight")
