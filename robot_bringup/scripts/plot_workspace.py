#!/usr/bin/env python3
"""Draw where the arms can reach at three heights: plot_workspace.py [output.png]."""
import io
from pathlib import Path
import subprocess
import sys

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import matplotlib
matplotlib.use('Agg')
from matplotlib.colors import LinearSegmentedColormap  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402

INK, MUTED, SURFACE = '#191919', '#666666', '#ffffff'
BLUES = LinearSegmentedColormap.from_list('blues', ['#cce3fd', '#84b9f3', '#338ced', '#0f4a96'])


def main():
    out = Path(sys.argv[1] if len(sys.argv) > 1 else 'workspace.png')
    path = Path(get_package_share_directory('delta_description')) / 'config' / 'delta_geometry.yaml'
    zone = yaml.safe_load(path.read_text())['work_zone']
    heights = [zone['top'], (zone['top'] + zone['bottom']) / 2, zone['bottom']]
    tool = Path(get_package_prefix('delta_motion')) / 'lib' / 'delta_motion' / 'workspace_map'
    text = subprocess.run([tool, path, *map(str, heights)], capture_output=True, text=True,
                          check=True).stdout
    data = np.genfromtxt(io.StringIO(text), delimiter=',', skip_header=1)
    n = int(round((len(data) / 3) ** 0.5))
    plt.rcParams.update({'font.family': 'sans-serif', 'text.color': INK, 'axes.labelcolor': MUTED,
                         'xtick.color': MUTED, 'ytick.color': MUTED, 'axes.edgecolor': '#c3c2b7'})
    figure, axes = plt.subplots(1, 3, figsize=(13, 5.2), sharey=True, facecolor=SURFACE,
                                layout='constrained')
    turn = np.linspace(0, 2 * np.pi, 200)
    for axis, z, block in zip(axes, heights, data.reshape(3, n, n, 4)):
        x, y, angle = block[..., 0] * 1e3, block[..., 1] * 1e3, block[..., 3]
        image = axis.pcolormesh(x, y, angle, cmap=BLUES, vmin=0, vmax=35, rasterized=True)
        r = zone['radius'] * 1e3
        axis.plot(r * np.cos(turn), r * np.sin(turn), color=SURFACE, lw=5)
        axis.plot(r * np.cos(turn), r * np.sin(turn), color=INK, lw=2)
        radius = np.hypot(x, y)
        nearest = radius[np.isnan(angle)].min()
        inside = np.nanmax(np.where(radius <= r, angle, np.nan))
        level = '  (belt surface)' if z == zone['bottom'] else ''
        axis.set_title(f'z = {z * 1e3:.0f} mm{level}', loc='left', fontsize=12, color=INK)
        axis.set_xlabel(f'x [mm]\n\nclosest reach limit: r = {nearest:.0f} mm\n'
                        f'largest angle in the work zone: {inside:.1f}°')
        axis.set(xlim=(-430, 430), ylim=(-430, 430))
        axis.set_aspect('equal')
        axis.set_facecolor(SURFACE)
        axis.spines[['top', 'right']].set_visible(False)
    axes[0].set_ylabel('y [mm]')
    axes[0].annotate(f'work zone Ø{2 * zone["radius"] * 1e3:.0f} mm', (0, -r), (0, -r - 85),
                     ha='center', color=INK, arrowprops={'arrowstyle': '-', 'color': INK})
    bar = figure.colorbar(image, ax=axes, shrink=0.8, pad=0.01)
    bar.set_label('largest ball-joint angle [°], limit 35°')
    bar.outline.set_visible(False)
    figure.suptitle('Where the cup can go: colour = all joints within their limits', x=0.01,
                    ha='left', fontsize=14)
    figure.savefig(out, dpi=130, bbox_inches='tight', pad_inches=0.15)
    print(out)


if __name__ == '__main__':
    main()
