#!/usr/bin/env python3
"""Plot matched delivery times and disclose the full attempt denominator."""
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
    pairs = data["pairs"]
    if not data["final"] or not pairs or not all(p["both_successful"] for p in pairs):
        raise RuntimeError("A finalized, successful matched matrix is required")
    font = FontProperties(fname="/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
    figure, axis = plt.subplots(figsize=(7.6, 3.9))
    positions = list(range(len(pairs)))
    for offset, key, title, color in (
            (-0.19, "single_sim_s", "单车顺序", "#437098"),
            (0.19, "multi_sim_s", "三车协同", "#297f79")):
        bars = axis.bar([x + offset for x in positions], [p[key] for p in pairs],
                        width=0.34, label=title, color=color)
        for bar in bars:
            axis.text(bar.get_x() + bar.get_width() / 2, bar.get_height() + 13,
                      f"{bar.get_height():.1f}", ha="center", fontsize=10)
    axis.set_xticks(positions, [f"种子 {p['seed']}" for p in pairs], fontproperties=font)
    axis.set_ylabel("整批完成耗时（仿真秒）", fontproperties=font)
    axis.set_ylim(0, max(p["single_sim_s"] for p in pairs) * 1.22)
    axis.set_axisbelow(True)
    axis.grid(axis="y", alpha=0.18)
    axis.spines[["top", "right"]].set_visible(False)
    axis.legend(prop=font, loc="upper right", frameon=False, ncol=2)
    one, three = data["modes"]["1"], data["modes"]["3"]
    caption = (f"全部尝试成功率：单车 {one['successful']}/{one['planned']}，"
               f"三车 {three['successful']}/{three['planned']}；"
               f"配对平均耗时比 {data['paired_mean_time_ratio']:.2f}。")
    figure.text(0.1, 0.075, caption, fontproperties=font, fontsize=10)
    figure.text(0.1, 0.025, "耗时图使用每个种子最后一次尝试；首次失败仍计入成功率。",
                fontproperties=font, fontsize=9, color="#4f5964")
    figure.subplots_adjust(bottom=0.24, left=0.1, right=0.98, top=0.96)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(args.output, dpi=200, facecolor="white")
    plt.close(figure)


if __name__ == "__main__":
    main()
