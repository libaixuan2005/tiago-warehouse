#!/usr/bin/env python3
"""Plot completed, matched single-robot and three-robot delivery runs."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.font_manager import FontProperties  # noqa: E402


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("results", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    data = json.loads(args.results.read_text())
    if not data["comparisons"]:
        raise RuntimeError("No completed matched experiment pair")
    runs = {run["trial"]: run for run in data["fleet"]}
    pair = max(data["comparisons"], key=lambda item: (
        str(item["seed"]) == "42",
        (Path(item["serial"]) / "result.json").stat().st_mtime))
    first, second = runs[pair["serial"]], runs[pair["multi"]]
    values = [first["batch_sim_s"], second["batch_sim_s"]]
    font = FontProperties(fname="/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
    figure, axis = plt.subplots(figsize=(7.6, 2.7), layout="constrained")
    axis.barh([1, 0], values, height=0.52, color=["#437098", "#297f79"])
    axis.set_yticks([1, 0], labels=["单车顺序", "三车协同"], fontproperties=font)
    axis.set_xlabel("整批完成耗时（仿真秒）", fontproperties=font)
    axis.set_xlim(0, max(values) * 1.18)
    axis.set_axisbelow(True)
    axis.grid(axis="x", alpha=0.18)
    for index, seconds in zip([1, 0], values):
        axis.text(seconds + max(values) * 0.025, index, f"{seconds:.1f}",
                  va="center", fontsize=11)
    axis.spines[["top", "right"]].set_visible(False)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(args.output, dpi=200, facecolor="white")
    plt.close(figure)


if __name__ == "__main__":
    main()
