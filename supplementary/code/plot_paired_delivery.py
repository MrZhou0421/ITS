"""Plot complete-delivery energy for the 428 common cases at 55 kJ per sortie."""
import argparse
import csv
from pathlib import Path
from statistics import mean

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Rectangle


ENERGY_COLUMNS = ("distance_kj", "planned_time_kj", "motion_kj")
MAP_IDS = ("open_2floor", "warehouse_obstacles", "central_pillar_detour", "multilevel_5floor")
INK = "#202D32"
MUTED = "#53626A"
GRID = "#EAEEF0"
BASELINE = "#A1ADB4"
PLANNED = "#6B8E97"
MOTION = "#1A6C61"

TEXT = {
    "en": {
        "titles": ("Overall", "By layout"),
        "policies": ("Straight-line", "Planned time", "Motion model"),
        "maps": ("Open two-storey", "Warehouse", "Central pillar", "Five-storey"),
        "saving": "Saving",
        "axis": "Complete-delivery energy (kJ/task)",
        "chart_geometry": (.149, .636, .274),
        "legend_x": (.699, .839),
    },
    "zh": {
        "titles": ("整体对照", "分地图对照"),
        "policies": ("直线距离", "规划航时", "运动模型"),
        "maps": ("开放式双层", "仓库", "中央立柱", "五层布局"),
        "saving": "节能率",
        "axis": "整单能耗（kJ/任务）",
        "chart_geometry": (.123, .606, .309),
        "legend_x": (.664, .776),
    },
}


def load_cohort(input_path):
    with input_path.open(newline="", encoding="utf-8") as stream:
        rows = [row for row in csv.DictReader(stream) if row["cohort"] == "common_three"]
    if len(rows) != 428 or {row["sortie_budget_kj"] for row in rows} != {"55"}:
        raise ValueError("Expected the 428 common three-policy cases at the 55 kJ limit.")
    if {row["map_id"] for row in rows} != set(MAP_IDS):
        raise ValueError("Expected the four archived map conditions.")
    return rows


def figure_style(language, font_dir):
    family = "DejaVu Sans"
    pdf_font_type = 42
    if language == "zh":
        regular = font_dir / "ChineseSans-Regular.otf"
        bold = font_dir / "ChineseSans-Bold.otf"
        font_manager.fontManager.addfont(regular)
        font_manager.fontManager.addfont(bold)
        family = font_manager.FontProperties(fname=regular).get_name()
        pdf_font_type = 3
    return {
        "font.family": family,
        "font.size": 8.6,
        "pdf.fonttype": pdf_font_type,
        "xtick.color": MUTED,
        "text.color": INK,
    }


def set_energy_axis(ax, vertical_limits):
    ax.set(xlim=(0, 215), xticks=(0, 50, 100, 150, 200),
           ylim=vertical_limits, yticks=[])
    ax.set_axisbelow(True)
    ax.grid(axis="x", color=GRID, linewidth=.6)
    ax.spines[["top", "left", "right"]].set_visible(False)
    ax.spines["bottom"].set(color="#AAB3B8", linewidth=.55)
    ax.tick_params(axis="x", length=2, width=.55, labelsize=7.6, pad=3)


def make_figure(input_path, output_path, *, language="en", font_dir=None):
    rows = load_cohort(input_path)
    labels = TEXT[language]
    overall = [mean(float(row[column]) for row in rows) for column in ENERGY_COLUMNS]

    with plt.rc_context(figure_style(language, font_dir)):
        fig = plt.figure(figsize=(7.04, 2.14), facecolor="white")
        title_size = 9.1 if language == "en" else 10.4
        fig.text(.026, .903, f"(a)  {labels['titles'][0]}", fontsize=title_size, weight="bold")
        fig.text(.496, .903, f"(b)  {labels['titles'][1]}", fontsize=title_size, weight="bold")
        for x, name, color in zip(labels["legend_x"], labels["policies"][::2], (BASELINE, MOTION)):
            fig.add_artist(Rectangle((x, .901), .0135, .0444, transform=fig.transFigure,
                                     facecolor=color, edgecolor="none"))
            fig.text(x + .019, .904, name, fontsize=8.15, color=MUTED)
        fig.text(.984, .788, labels["saving"], ha="right", fontsize=8.1, color=MUTED)
        fig.text(.515, .058, labels["axis"], ha="center", va="center", fontsize=8.3, color=MUTED)

        left_x, right_x, width = labels["chart_geometry"]
        left = fig.add_axes([left_x, .232, width, .53])
        right = fig.add_axes([right_x, .232, width, .53])
        saving_column = (.984 - right_x) / width
        set_energy_axis(left, (-.47, 2.52))
        set_energy_axis(right, (-.51, 3.54))

        for y, name, value, color in zip((2, 1, 0), labels["policies"], overall, (BASELINE, PLANNED, MOTION)):
            left.text(-.06, y, name, transform=left.get_yaxis_transform(),
                      ha="right", va="center", fontsize=8.65, clip_on=False)
            left.barh(y, value, height=.38, color=color)
            left.text(value + 4.8, y, f"{value:.2f}", va="center", fontsize=8.65,
                      weight="bold", color=MOTION if color == MOTION else INK)

        for y, map_id, name in zip((3, 2, 1, 0), MAP_IDS, labels["maps"]):
            cases = [row for row in rows if row["map_id"] == map_id]
            baseline = mean(float(row["distance_kj"]) for row in cases)
            motion = mean(float(row["motion_kj"]) for row in cases)
            reduction = 100 * (1 - motion / baseline)
            right.text(-.05, y, name, transform=right.get_yaxis_transform(),
                       ha="right", va="center", fontsize=8.65, clip_on=False)
            right.barh(y + .15, baseline, height=.235, color=BASELINE)
            right.barh(y - .15, motion, height=.235, color=MOTION)
            right.text(saving_column, y, f"{reduction:.2f}%", transform=right.get_yaxis_transform(),
                       ha="right", va="center", fontsize=8.65, weight="bold", color=MOTION, clip_on=False)

        fig.savefig(output_path)
        plt.close(fig)


if __name__ == "__main__":
    here = Path(__file__).resolve().parent
    if (here / "figure_data").is_dir():
        default_data = here / "figure_data" / "paired_dispatch_energy.csv"
        default_output = here / "images" / "dispatch_energy.pdf"
        default_language = "zh"
    else:
        default_data = here.parent / "data" / "paired_dispatch_energy.csv"
        default_output = here.parent / "dispatch_energy.pdf"
        default_language = "en"

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, default=default_data)
    parser.add_argument("--output", type=Path, default=default_output)
    parser.add_argument("--language", choices=TEXT, default=default_language)
    parser.add_argument("--font-dir", type=Path, default=here / "fonts")
    args = parser.parse_args()
    make_figure(args.data, args.output, language=args.language, font_dir=args.font_dir)
