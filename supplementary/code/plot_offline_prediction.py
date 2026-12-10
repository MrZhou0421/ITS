"""Render the archived 18-route SITL comparison as single-column vector artwork."""
import argparse
from pathlib import Path

import matplotlib

matplotlib.use('Agg')

import matplotlib.pyplot as plt
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input', type=Path, help='Archived scatter-plot coordinates as CSV')
    parser.add_argument('output', type=Path, help='Output vector PDF')
    args = parser.parse_args()

    estimates, reference = np.loadtxt(args.input, delimiter=',', skiprows=1, unpack=True)
    assert len(estimates) == 18 and len(reference) == 18
    slope, intercept = np.polyfit(estimates, reference, 1)

    plt.rcParams.update({
        'font.family': 'DejaVu Sans', 'font.size': 8.5,
        'pdf.fonttype': 42, 'axes.linewidth': 0.75,
        'axes.labelcolor': '#1F3542', 'xtick.color': '#1F3542', 'ytick.color': '#1F3542',
    })
    figure = plt.figure(figsize=(3.38, 2.77))
    axes = figure.add_axes([0.168, 0.173, 0.785, 0.765])
    axes.set(xlim=(0, 50), ylim=(0, 50), xticks=range(0, 51, 10), yticks=range(0, 51, 10),
             xlabel='Offline energy estimate (kJ)', ylabel='SITL reference energy (kJ)')
    axes.spines[['right', 'top']].set_visible(False)
    axes.spines[['left', 'bottom']].set_color('#495B65')
    axes.tick_params(length=3, width=0.75, pad=3)
    axes.plot([0, 50], [0, 50], color='#697980', lw=0.9, linestyle=(0, (4, 3)), zorder=1)
    axes.plot([0, 50], [intercept, 50*slope + intercept], color='#A4493E', lw=1.45, zorder=2)
    axes.scatter(estimates, reference, s=24, color='#285D83', edgecolor='white',
                 linewidths=0.55, zorder=3)
    axes.text(0.96, 0.08, 'Spearman ρ = 0.99\nMAPE = 13.6%', transform=axes.transAxes,
              ha='right', va='bottom', linespacing=1.35, color='#1F3542')
    figure.savefig(args.output)
    plt.close(figure)


if __name__ == '__main__':
    main()
