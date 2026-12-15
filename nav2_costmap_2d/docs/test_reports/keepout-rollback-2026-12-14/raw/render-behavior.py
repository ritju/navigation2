import csv
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Rectangle
import numpy as np


def plot_keepout(report):
    source = report / "raw" / "keepout-sample.log"
    rows = [
        row for row in csv.reader(source.read_text().splitlines())
        if row and row[0] in {"GRID", "BOUNDS"}
    ]
    grid_rows = [row[1:] for row in rows if row[0] == "GRID"]
    bounds = {row[1]: tuple(map(float, row[2:])) for row in rows if row[0] == "BOUNDS"}
    if len(grid_rows) != 400 or len(bounds) != 2:
        raise ValueError("Expected four 10 × 10 grids and a pair of bounds")
    measurements = np.full((4, 2, 10, 10), -1, dtype=int)
    for step, x, y, actual, expected in (map(int, row) for row in grid_rows):
        measurements[step - 1, :, y, x] = (actual, expected)
    if np.any(measurements < 0) or not np.all(np.isin(measurements, [0, 254])):
        raise ValueError("Incomplete grid or unexpected cost values")

    figure, axes = plt.subplots(1, 2, figsize=(8.7, 5.7), layout="constrained")
    figure.suptitle("Keepout filter after mask republication", fontsize=16, weight="bold")
    cmap = ListedColormap(["#e9eff3", "#bc514b"])
    for axis, step, title in zip(axes, [0, 2], ["Overlapping window", "After corner window"]):
        actual, expected = measurements[step]
        axis.imshow(actual, extent=(0, 10, 0, 10), origin="lower", cmap=cmap, vmin=0, vmax=254)
        axis.set_title(title)
        axis.set(xlabel="x (m)", ylabel="y (m)", xticks=range(0, 11, 2), yticks=range(0, 11, 2))
        axis.set_xticks(range(11), minor=True)
        axis.set_yticks(range(11), minor=True)
        axis.grid(which="both", color="white", linewidth=0.65)
        box = bounds["output"] if step == 0 else (5, 5, 6, 6)
        x, y, x_max, y_max = box
        axis.add_patch(Rectangle(
            (x, y), x_max - x, y_max - y, fill=False, ec="#175988", lw=2, linestyle="--"))
        lethal = np.count_nonzero(actual == 254)
        mismatches = np.count_nonzero(actual != expected)
        axis.text(0.03, 0.96, f"Cost 254: {lethal} cells\nMismatches: {mismatches}",
                  transform=axis.transAxes, va="top",
                  bbox={"facecolor": "white", "edgecolor": "none", "alpha": 0.9})
    start = ", ".join(f"{value:g}" for value in bounds["input"])
    end = ", ".join(f"{value:g}" for value in bounds["output"])
    figure.supxlabel(f"1 m/cell · gray: cost 0 · red: cost 254 · dashed: update window\n"
                     f"updateBounds (min x, min y, max x, max y): ({start}) → ({end}) m",
                     fontsize=10)
    figure.savefig(report / "keepout-grid.png", dpi=160)
    plt.close(figure)

    with (report / "raw" / "keepout-grid.csv").open("w") as output:
        writer = csv.writer(output)
        writer.writerow(["step", "x_cell", "y_cell", "actual_cost", "expected_cost"])
        writer.writerows(grid_rows)
    (report / "raw" / "keepout-bounds.json").write_text(json.dumps(bounds, indent=2) + "\n")


def plot_map_switch(report):
    runs = {}
    for phase in ["publish", "response"]:
        source = report / "raw" / f"map-switch-{phase}" / "report.json"
        if source.exists():
            data = json.loads(source.read_text())
            if data.get("switches"):
                runs[phase] = data
    if not runs:
        return
    figure, axes = plt.subplots(1, len(runs), figsize=(7.8, 4.3), squeeze=False, sharey=True,
                               layout="constrained")
    figure.suptitle("Map switching during injected transport delay", fontsize=14, weight="bold")
    for axis, (phase, data) in zip(axes.flat, runs.items()):
        switches = data["switches"]
        indexes = [row["index"] + 1 for row in switches]
        response = [row["response_seconds"] for row in switches]
        gap = [row["max_heartbeat_gap_seconds"] for row in switches]
        threshold = data["arguments"]["bond_timeout"]
        axis.bar(np.array(indexes) - 0.15, response, width=0.28, color="#40647a", label="LoadMap response")
        axis.bar(np.array(indexes) + 0.15, gap, width=0.28, color="#d38247", label="Max heartbeat gap")
        axis.axhline(threshold, color="#962d32", linestyle="--", label=f"Bond timeout ({threshold:g} s)")
        axis.set(xticks=indexes, xlabel="Switch attempt", title=f"{phase.capitalize()} delay: 4.5 s")
        axis.grid(axis="y", alpha=0.25)
        for index, value in zip(indexes, gap):
            axis.annotate(f"{value:.2f}", (index + 0.15, value), xytext=(0, 3),
                          textcoords="offset points", ha="center", fontsize=9)
    axes[0, 0].set_ylabel("Seconds")
    handles, labels = axes[0, 0].get_legend_handles_labels()
    figure.supxlabel("  •  ".join(labels), fontsize=10)
    axes[0, 0].legend(loc="center", fontsize=8)
    figure.savefig(report / "map-switch-heartbeat.png", dpi=160)
    plt.close(figure)


report_dir = Path(sys.argv[1])
if (report_dir / "raw" / "keepout-sample.log").exists():
    plot_keepout(report_dir)
plot_map_switch(report_dir)
