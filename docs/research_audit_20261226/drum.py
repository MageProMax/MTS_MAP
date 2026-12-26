"""Second workload. Compare authored clutter with one barrel absent, offline only."""
import argparse
import importlib.util
import json
from pathlib import Path

from scipy.ndimage import label
import numpy as np
from handoff import BUNDLE, MetricGrid, file_hash, load, shortest

BASE = BUNDLE.parents[1]
SOURCE = BASE / 'navigation_scene/navigation_lab_dynamic/scenarios.json'
POINTS = dict(P=[8.9, -13.6], A=[17.5, -17.4], B=[11.625, -13.075])


def compare():
    spec = importlib.util.spec_from_file_location('factory_raster', BASE / 'rebuild.py')
    rebuild = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(rebuild)
    source = json.loads(SOURCE.read_text())
    obstacles = source['obstacles']
    drum = obstacles[43]
    assert drum['name'] == 'Drum' and drum['loc'][:2] == [11.2, -16.4]
    assert POINTS['A'] == source['checkpoint_poses_xyz']['G3'][:2]
    grid, meta = load(False)
    out = dict(scope='Offline only, static 2D projection of obstacle specs on v3. '
                     'No people, fire zones, online sensors, door motion or vehicle dynamics.',
               point_xy=POINTS, drum_index_zero_based=43, drum=drum,
               source_sha256=file_hash(SOURCE), map_revision=meta['map_version']['revision'],
               uncertainty_m=meta['annotation_uncertainty_m'], results=[])
    plots = {}
    for present in (True, False):
        objects = [obj for i, obj in enumerate(obstacles) if present or i != 43]
        data = np.where(rebuild.raster(objects), 100, grid.data)
        case = MetricGrid(data, grid.resolution, grid.origin)
        if present:
            out['prior_example_positions_with_clutter'] = {
                name: bool(case.safe_mask(.45 + meta['annotation_uncertainty_m'])[case.cell(p)])
                for name, p in {'P': [10.9, 10.], 'A': [6., 9.], 'B': [11., 8.]}.items()}
        for radius in (.45, .50, .55, .60, .65):
            mask = case.safe_mask(radius + meta['annotation_uncertainty_m'])
            components, _ = label(mask)
            indices = {k: components[case.cell(p)] for k, p in POINTS.items()}
            assert all(indices.values())
            for degree in (4, 8):
                lengths, routes = shortest(case, mask, degree, POINTS)
                for k in ('A', 'B'):
                    assert (indices['P'] == indices[k]) == (lengths[k] is not None)
                out['results'].append(dict(drum_present=present, radius_m=radius,
                                           neighbors=degree, metres_from_P=lengths))
                if degree == 8 and radius in (.45, .60):
                    plots[present, radius] = case, mask, routes, lengths
    # Verify the three decisions depend on both observation and authorization.
    assert plots[True, .45][3]['A'] and plots[False, .60][3]['A']
    assert plots[True, .60][3]['A'] is None and plots[True, .60][3]['B']
    return out, plots


def plot(plots, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    from matplotlib.font_manager import FontProperties
    import matplotlib.patheffects as pe
    fonts = '/usr/share/fonts/opentype/noto/NotoSansCJK-'
    regular, bold = (FontProperties(fname=fonts + w + '.ttc') for w in ('Regular', 'Bold'))
    fig, axes = plt.subplots(1, 3, figsize=(13.2, 5.35))
    fig.subplots_adjust(left=.037, right=.984, top=.79, bottom=.19, wspace=.13)
    fig.text(.037, .911, '一个桶的位置，能否改变取件决定？', fontproperties=bold, fontsize=20, color='#102f45')
    fig.text(.037, .84, 'P 为取件点，A 为指定交接点，B 仅在 A 不可达且工单允许时启用。圆圈标记同一处桶位。', fontproperties=regular, fontsize=12, color='#345267')
    keys = [(True, .45), (False, .60), (True, .60)]
    for i, (ax, key) in enumerate(zip(axes, keys)):
        grid, mask, paths, lengths = plots[key]
        category = np.where(grid.data != 0, 2, np.where(mask, 0, 1))
        ax.imshow(category, origin='lower', extent=(-20, 20, -20, 20), interpolation='nearest',
                  cmap=ListedColormap(['#f7fafb', '#d6e1e6', '#41596a']), vmin=0, vmax=2)
        ax.add_patch(plt.Circle((11.2, -16.4), .52, edgecolor='#ce4b29', fill=False,
                                lw=1.8, linestyle='solid' if key[0] else 'dashed'))
        goal = 'A' if i < 2 else 'B'
        color = '#006e66' if i < 2 else '#a3460b'
        ax.plot(*paths[goal].T, lw=2.7, color=color)
        for k, point in POINTS.items():
            x, y = grid.world(grid.cell(point))
            ax.scatter(x, y, s=55, color='#132d42', zorder=5, edgecolor='white')
            ax.annotate(k, (x, y), xytext=(-12, 6) if k == 'P' else (5, 5), textcoords='offset points', fontweight='bold',
                        color='#132d42', fontsize=11, path_effects=[pe.withStroke(linewidth=2, foreground='white')])
        ax.set(xlim=(7.2, 19.1), ylim=(-19.9, -10.6), xticks=[8, 10, 12, 14, 16, 18],
               yticks=[-19, -17, -15, -13, -11])
        ax.tick_params(length=0, labelsize=8, colors='#4c6877')
        ax.spines[:].set_visible(False)
        title = ['桶在位 · 空载半径 0.45 m', '移除该桶 · 假设载件半径 0.60 m', '桶在位 · 假设载件半径 0.60 m'][i]
        ax.set_title(title, fontproperties=bold, fontsize=12, color='#17394f', pad=8)
        description = ('P → A   %.2f m' % lengths['A'] if i < 2 else 'A 不可达，P → B   %.2f m' % lengths['B'])
        ax.text(.5, -.16, description, transform=ax.transAxes, ha='center', fontproperties=bold,
                fontsize=13, color=color)
    fig.text(.037, .035, '厂房 v3 加场景杂物的离线二维投影，单位为米。深色为障碍，浅灰蓝为净空不足。八邻接路径未纳入人员、火区与运动控制。', fontproperties=regular, fontsize=10, color='#345267')
    fig.savefig(path, dpi=155)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plot', type=Path)
    args = parser.parse_args()
    data, panels = compare()
    if args.plot:
        plot(panels, args.plot)
    print(json.dumps(data, indent=2, allow_nan=False))
