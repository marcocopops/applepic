#!/usr/bin/env python3
"""Plot the learning curve of the README from learning/reports/learning_curve.json.

Usage: scripts/plot_learning.py [out.png]    (data made by learning/scripts/readme_media.py curve)
"""
import json
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
INK, SOFT, GRID = '#191919', '#666666', '#e6e6e6'
EXACT, ERRORS = '#257de0', '#f47230'


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, 'docs/media/learning_curve.png')
    with open(os.path.join(ROOT, 'learning/reports/learning_curve.json'), encoding='utf-8') as f:
        data = json.load(f)
    errors, place = (min(p['minutes'] for p in data['exact']['points'] if p['phase'] == phase) for phase in (1, 2))

    plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 11, 'text.color': INK})
    fig, ax = plt.subplots(figsize=(9.6, 4.3))
    end = max(p['minutes'] for p in data['exact']['points'])
    ax.axvspan(errors, place, color='#f4f4f4', lw=0, zorder=0)
    ax.axvspan(place, end, color='#ebebeb', lw=0, zorder=0)
    for key, color, label in (('exact', EXACT, 'tested with exact sensors'),
                              ('with_errors', ERRORS, 'tested with camera, encoder and motor errors')):
        points = data[key]['points']
        # A run saves its last checkpoint next to the first one of the next run: keep one of the two.
        points = [p for p, after in zip(points, points[1:] + [None]) if not after or after['minutes'] - p['minutes'] > 0.5]
        ax.plot([p['minutes'] for p in points], [100 * p['success'] for p in points], color=color, lw=2,
                marker='o', ms=5.5, mec='white', mew=1.2, solid_capstyle='round', clip_on=False, zorder=3, label=label)
    for start, text in ((0, '1. Everything known exactly'), (errors, '2. With errors'), (place, '3. One look, right place')):
        ax.text(start, 106, text, color=SOFT)
    ax.legend(loc='lower left', bbox_to_anchor=(0.13, 0.03), frameon=False, labelcolor=INK)

    ax.set_xlim(0, end)
    ax.set_ylim(0, 100)
    ax.set_yticks(range(0, 101, 25), [f'{v} %' for v in range(0, 101, 25)])
    ax.set_xticks(range(0, int(end) + 1, 10))
    ax.set_xlabel('minutes of training on one laptop GPU', color=SOFT)
    ax.set_title('Share of picks that succeed', loc='left', pad=36, fontweight='bold', fontsize=13)
    ax.grid(axis='y', color=GRID, lw=1)
    ax.set_axisbelow(True)
    ax.tick_params(length=0, colors=SOFT)
    for side in ax.spines.values():
        side.set_visible(False)
    fig.savefig(out, dpi=170, bbox_inches='tight', pad_inches=0.2, facecolor='white')
    return 0


if __name__ == '__main__':
    sys.exit(main())
