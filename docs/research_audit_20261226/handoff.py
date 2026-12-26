"""Counterfactual handoff on the factory v3 structural grid. No ROS or commands.

Grid distances are between the centers of the cells containing the given
points. No Nav2 dynamics, timings, real payload or physical closures implied.
"""
import json
from itertools import product
from pathlib import Path

import numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra
from rm_mts_map.metric import MetricGrid, file_hash, polygon_margin

ROOT = Path(__file__).resolve().parents[2]
BUNDLE = ROOT / 'src/rm_bnrobot_nav/maps/map_fire/mts/bundle_factory_v3'
POINTS = {'P': [10.9, 10.], 'A': [6., 9.], 'B': [11., 8.], 'G2': [16., 10.]}
# Synthetic work barrier across the southern exit. Only applied to an in-memory copy.
BARRIER = (8.1, 12.9, 5.9, 6.1)


def load(closed):
    manifest = json.loads((BUNDLE / 'manifest.json').read_text())
    for name in ('metric.npz', 'semantic.json'):
        assert file_hash(BUNDLE / name) == manifest['files'][name]
    semantic = json.loads((BUNDLE / 'semantic.json').read_text())
    assert not manifest['closed_portals']
    assert all(r['risk'] < .7 and r['traversability'] not in ('avoid', 'blocked')
               for r in semantic['regions'])
    workshop = next(r for r in semantic['regions'] if r['id'] == 'production_workshop')
    assert all(polygon_margin(*p, workshop['polygon']) > 0 for p in POINTS.values())
    with np.load(BUNDLE / 'metric.npz', allow_pickle=False) as raw:
        data, res, origin = raw['data'], float(raw['resolution']), raw['origin'].tolist()
    if closed:
        assert origin[2] == 0
        x = origin[0] + (np.arange(data.shape[1]) + .5) * res
        y = origin[1] + (np.arange(data.shape[0]) + .5) * res
        x0, x1, y0, y1 = BARRIER
        data[np.ix_((y >= y0) & (y < y1), (x >= x0) & (x < x1))] = 100
    return MetricGrid(data, res, origin), manifest


def shortest(grid, mask, degree, points=POINTS):
    """No diagonal corner cutting. All recovered polylines are checked by MTS."""
    ids = np.arange(mask.size).reshape(mask.shape)
    horizontal = mask[:, :-1] & mask[:, 1:]
    vertical = mask[:-1, :] & mask[1:, :]
    u = [ids[:, :-1][horizontal], ids[:-1, :][vertical]]
    v = [ids[:, 1:][horizontal], ids[1:, :][vertical]]
    weights = [np.ones(len(x)) for x in u]
    if degree == 8:
        ok = horizontal[1:] & horizontal[:-1]
        u += [ids[:-1, :-1][ok], ids[:-1, 1:][ok]]
        v += [ids[1:, 1:][ok], ids[1:, :-1][ok]]
        weights += [np.full(int(ok.sum()), np.sqrt(2.))] * 2
    graph = csr_matrix((np.concatenate(weights), (np.concatenate(u), np.concatenate(v))),
                       shape=(mask.size, mask.size))
    vertices = {k: int(ids[grid.cell(xy)]) for k, xy in points.items()}
    assert all(mask.flat[x] for x in vertices.values())
    dist, prev = dijkstra(graph, directed=False, indices=vertices['P'], return_predecessors=True)
    result, paths = {}, {}
    for name, target in vertices.items():
        if name == 'P':
            continue
        if not np.isfinite(dist[target]):
            result[name] = None
            continue
        chain = [target]
        while chain[-1] != vertices['P']:
            parent = int(prev[chain[-1]])
            assert parent >= 0
            chain.append(parent)
        path = [grid.world(divmod(i, grid.width)) for i in reversed(chain)]
        assert grid.validate_path(path, mask)
        length = float(dist[target]) * grid.resolution
        assert abs(np.linalg.norm(np.diff(path, axis=0), axis=1).sum() - length) < 1e-6
        paths[name] = np.array(path)
        result[name] = round(length, 4)
    return result, paths


def study():
    runs, selected = [], []
    for closed in [False, True]:
        grid, meta = load(closed)
        for r in ([meta['robot_radius_m'], .50, .55, .60, .65, .70] if not closed else [.45, .60]):
            mask = grid.safe_mask(r + meta['annotation_uncertainty_m'])
            for degree in (4, 8):
                distances, paths = shortest(grid, mask, degree)
                runs.append(dict(synthetic_barrier=closed, radius_m=r, neighbors=degree,
                                 metres_from_P=distances))
                if degree == 8 and ((not closed and r == .45) or r == .60):
                    selected.append((grid, mask, paths, distances))
    return dict(scope='Offline grid sensitivity, distances in metres, null = no grid path. No runtime change.',
                map_revision=meta['map_version']['revision'], region='production_workshop',
                point_xy=POINTS, barrier_xmin_xmax_ymin_ymax=BARRIER,
                resolution_m=grid.resolution, uncertainty_m=meta['annotation_uncertainty_m'],
                runs=runs, fixtures=fixtures(runs)), selected


def fixtures(runs):
    """Full-information labels and paired partial observations, NOT policy scores.

    The barrier is the sole hidden variable, fixed after a possible change.
    B is permitted only when A is established unreachable. The evaluator
    fields must never be exposed to a planner.
    """
    lookup = {(row['radius_m'], row['synthetic_barrier']): row['metres_from_P']
              for row in runs if row['neighbors'] == 8}
    cases = []
    for radius, authorized, fresh, closed in product((.45, .60), (False, True),
                                                      (False, True), (False, True)):
        instruction = ('在 P 取件后送到 A。' +
                       ('仅当 A 不可达时，允许改送 B。' if authorized else '不得改送其他点。') +
                       '没有可行的授权交接点就先不要装载。')
        def action(blocked):
            lengths = lookup[radius, blocked]
            if lengths['A'] is not None:
                return 'load_for_A'
            if authorized and lengths['B'] is not None:
                return 'load_for_B'
            return 'hold_before_loading'
        alternatives = {action(b) for b in [False, True]}
        needs_observation = not fresh and len(alternatives) > 1
        cases.append(dict(
            visible=dict(instruction=instruction, after_load_radius_m=radius,
                         barrier_evidence=('verified_closed' if closed else 'verified_open')
                         if fresh else 'previously_open_now_unknown'),
            evaluator_only=dict(barrier_closed=closed, full_info_choice=action(closed),
                                unique_choice_from_visible_evidence=not needs_observation)))
    return cases


def plot(selected, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    from matplotlib.font_manager import FontProperties
    f = FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
    bold = FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc')
    fig, axes = plt.subplots(1, 3, figsize=(12.8, 6.0))
    fig.subplots_adjust(left=.04, right=.99, top=.79, bottom=.18, wspace=.1)
    fig.text(.04,.92,'同一生产区里，取件后还能原路返回吗？',fontproperties=bold,fontsize=19,color='#162d40')
    fig.text(.04,.862,'厂房 v3 结构先验  /  八邻接最短路  /  P 为取件点，A 为主交接点，B 为需事先授权的备用点',
             fontproperties=f, fontsize=12, color='#3a586a')
    for i, (ax, (grid, mask, paths, distances)) in enumerate(zip(axes, selected)):
        category = np.where(grid.data != 0, 2, np.where(mask, 0, 1))
        ax.imshow(category, origin='lower', extent=(-20,20,-20,20), interpolation='nearest',
                  cmap=ListedColormap(['#f6f8f9','#d1dce1','#344c61']),vmin=0,vmax=2)
        if i == 2:
            x0,x1,y0,y1 = BARRIER
            ax.fill_between([x0,x1],[y0,y0],[y1,y1],color='#b33329')
        goal = 'A' if i < 2 else 'B'
        route = paths[goal]
        ax.plot(*route.T, lw=2.8, c='#00766b' if i < 2 else '#b25509')
        for k in ('P','A','B'):
            a, b = grid.world(grid.cell(POINTS[k]))
            ax.scatter(a,b,s=66,edgecolor='white',c='#182f47',zorder=5)
            ax.annotate(k, (a,b), xytext=(-17,5) if k=='A' else (7,5),textcoords='offset points',fontweight='bold',color='#142f43',fontsize=12)
        ax.set_xlim(3.8,14.8)
        ax.set_ylim(.5,12.2)
        ax.set_xticks([4,6,8,10,12,14])
        ax.set_yticks([2,4,6,8,10,12])
        ax.tick_params(length=0,labelsize=9,colors='#4c6877')
        ax.spines[:].set_visible(False)
        label = ['空载半径 0.45 m','假设载件半径 0.60 m','载件，增加临时围挡'][i]
        ax.set_title(label, fontproperties=bold, color='#1a3649',fontsize=13,pad=9)
        msg = ('P → A   %.2f m' % distances['A'] if i < 2
               else 'A 无路可达，P → B   %.2f m' % distances['B'])
        ax.text(.5,-.14,msg,transform=ax.transAxes,ha='center',fontproperties=bold,fontsize=13,
                color='#00766b' if i < 2 else '#a14608')
    fig.text(.04,.026,'坐标单位为米。深蓝为结构，浅蓝灰为净空不足，红色为假设围挡。该计算未包含在线杂物、人员或运动控制。',fontproperties=f,fontsize=10,color='#3a586a')
    fig.savefig(path, dpi=160)
    plt.close(fig)


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plot', type=Path)
    args = parser.parse_args()
    result, panels = study()
    if args.plot:
        plot(panels, args.plot)
    print(json.dumps(result, ensure_ascii=False, indent=2))
