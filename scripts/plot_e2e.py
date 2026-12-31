#!/usr/bin/env python3
"""Plot an end-to-end mission run: trajectory, trees, depot, apples picked vs left.

Usage: plot_e2e.py [--simple] trajectory.csv metrics.json out.png [apples_manifest.yaml [truth.csv]]
--simple: small image without axes nor title, for the README.
trajectory.csv is the pose the mission used; truth.csv (t, x, y) the ground truth, if different.
"""
import csv
import json
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import yaml  # noqa: E402


def main():
    simple = '--simple' in sys.argv
    if simple:
        sys.argv.remove('--simple')
    csv_path, metrics_path, png_path = sys.argv[1:4]
    manifest_path = (sys.argv[4] if len(sys.argv) > 4
                     else 'src/applepic_gazebo/worlds/orchard_apples.yaml')
    with open(manifest_path) as f:
        world = yaml.safe_load(f)
    with open(metrics_path) as f:
        m = json.load(f)
    with open(csv_path) as f:
        rows = list(csv.DictReader(f))
    truth = []
    if len(sys.argv) > 5:
        try:
            with open(sys.argv[5]) as f:
                truth = list(csv.DictReader(f))
        except OSError:
            pass
    left = set(m.get('apples_left', []))
    apples = world['apples']

    fig, ax = plt.subplots(figsize=(4, 3) if simple else (9, 7))
    if rows:
        ax.plot([float(r['x']) for r in rows], [float(r['y']) for r in rows],
                color='#1f5fa8', lw=1.0,
                label='robot (estimate)' if truth else 'robot (/localization/odom)')
    if truth:
        ax.plot([float(r['x']) for r in truth], [float(r['y']) for r in truth],
                color='#ff7f0e', lw=0.8, alpha=0.8, label='robot (ground truth)')
    ax.scatter(*zip(*world['trees']), color='#2e7d32', s=90, marker='^', label='trees')
    ax.scatter([world['depot'][0]], [world['depot'][1]], color='#555', s=90, marker='s',
               label='depot')
    gone = [(a['x'], a['y']) for a in apples if a['name'] not in left]
    still = [(a['x'], a['y']) for a in apples if a['name'] in left]
    if gone:
        ax.scatter(*zip(*gone), facecolors='none', edgecolors='#888', s=30,
                   label=f'apples picked ({len(gone)})')
    if still:
        ax.scatter(*zip(*still), color='#d62728', s=30, label=f'apples left ({len(still)})')
    ax.set_aspect('equal')
    if simple:
        ax.scatter([a['x'] for a in apples], [a['y'] for a in apples], color='#d62728', s=14, zorder=3, label='apples')
        ax.legend(*zip(*[(h, name) for h, name in zip(*ax.get_legend_handles_labels()) if name in ('trees', 'depot', 'apples')]),
                  loc='lower right', ncols=3, frameon=False, fontsize=8, handletextpad=0.1, columnspacing=1.0)
        ax.axis('off')
        fig.subplots_adjust(0, 0, 1, 1)
        fig.savefig(png_path, dpi=200)
        return 0
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.set_title(f'ApplePic e2e: {m["result"]} - unloaded {m["apples_unloaded"]}/'
                 f'{m["apples_total"]}, sim {m["sim_time_s"]:.0f} s, {m["distance_m"]:.0f} m')
    ax.legend(loc='center', frameon=False, fontsize=8)
    fig.savefig(png_path, dpi=100, bbox_inches='tight')
    return 0


if __name__ == '__main__':
    sys.exit(main())
