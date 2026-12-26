"""Small decision problem mined from one map. No policy or physical performance claims.
Use all 2^3 on/off layouts. The perfect single-fact test costs are illustrative.
"""
import argparse
from functools import lru_cache
import importlib.util
from itertools import product
import json
from pathlib import Path

import numpy as np
from scipy.ndimage import label

from drum import BASE, SOURCE, MetricGrid, load, file_hash, shortest

VARIABLES = (43, 44, 216)
NAMES = ('X', 'Y', 'Z')
POINTS = dict(P=[11.625, -13.075], A=[-.8, -17.4])
RADII = (.45, .60, .65)


def optimum(labels, costs):
    """Exact min cost to determine a Boolean answer under a uniform prior."""
    @lru_cache(None)
    def solve(possible):
        if len({labels[bits] for bits in possible}) == 1:
            return 0., []
        values = {}
        for i, name in enumerate(NAMES):
            groups = [tuple(x for x in possible if x[i] == value) for value in (0,1)]
            if not all(groups):
                continue
            values[name] = costs[i] + sum(len(group)*solve(group)[0] for group in groups)/len(possible)
        min_cost = min(values.values())
        return min_cost, [k for k in values if values[k] == min_cost]
    cost, first = solve(tuple(labels))
    return dict(cost_per_query=dict(zip(NAMES,costs)), optimal_first_choices=first,
                optimal_expected_cost=cost, query_all_cost=sum(costs))


def cases():
    spec = importlib.util.spec_from_file_location('factory_raster', BASE / 'rebuild.py')
    rebuild = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(rebuild)
    source = json.loads(SOURCE.read_text())
    assert source['checkpoint_poses_xyz']['S0'][:2] == POINTS['A']
    grid, meta = load(False)
    items = source['obstacles']
    static = rebuild.raster([ob for i,ob in enumerate(items) if i not in VARIABLES])
    layers = [rebuild.raster([items[i]]) for i in VARIABLES]
    rows, examples, metrics = [], {}, {}
    table = {r:{} for r in RADII}
    uncertainty = meta['annotation_uncertainty_m']
    tested_radii = [k/100 for k in range(45,71)]
    pass_patterns = {r:[] for r in tested_radii}
    for bits in product((0,1),repeat=3):
        layout = static.copy()
        for absent, layer in zip(bits, layers):
            if not absent:
                layout |= layer
        case = MetricGrid(np.where(layout,100,grid.data),grid.resolution,grid.origin)
        distances = {}
        for r in tested_radii:
            mask = case.safe_mask(r+uncertainty)
            comp, _ = label(mask)
            p, a = [comp[case.cell(xy)] for xy in POINTS.values()]
            status = ('invalid_endpoint' if not p or not a else
                      ('connected' if p == a else 'disconnected'))
            pass_patterns[r].append(status)
            if r not in RADII:
                continue
            assert status != 'invalid_endpoint'
            table[r][bits] = bool(p == a)
            lengths, paths = shortest(case,mask,8,POINTS)
            assert (lengths['A'] is not None) == (p == a)
            distances[str(r)] = lengths['A']
            if bits == (1,0,1):
                examples[r] = (case,mask,paths['A'],lengths['A'])
        rows.append(dict(absent_flags_XYZ=''.join(map(str,bits)),
                         eight_neighbor_metres_by_radius=distances))
    for r, answers in table.items():
        for (x,y,z), ok in answers.items():
            assert ok == bool(r == .45 or ((x or y) and (r == .60 or z)))
        metrics[str(r)] = [optimum(answers,c) for c in ((1,1,1),(1,1,5))]
    assert [metrics[str(r)][0]['optimal_expected_cost'] for r in RADII] == [0.,1.5,1.75]
    assert [row['optimal_expected_cost'] for row in metrics['0.65']] == [1.75,5.25]
    centers = {k:items[j]['loc'][:2] for k,j in zip(NAMES,VARIABLES)}
    minima = {str(k):round(float(np.linalg.norm(poly-centers['Z'],axis=1).min()),3)
              for k,(_,_,poly,_) in examples.items()}
    out = dict(scope='Post hoc three-fact case only. 1 means the specified drum is absent. All other clutter fixed. '
                     'Occupancy, not a measured prediction. One fact per perfect query. Uniform prior over 8 static worlds. '
                     'Query costs are illustrative units, not travel time, metres, frames or cameras.',
               source_sha256=file_hash(SOURCE), map_revision=meta['map_version']['revision'],
               points=POINTS, fact_to_obstacle_index=dict(zip(NAMES,VARIABLES)), xy=centers, uncertainty_m=uncertainty,
               min_distance_Z_to_example_path_vertices_m=minima, worlds=rows, exact_query_cost=metrics,
               radius_sensitivity_by_world_order=pass_patterns)
    return out, examples


def plot(out,examples,path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    from matplotlib.font_manager import FontProperties
    import matplotlib.patheffects as pe
    f,bold = [FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-'+w+'.ttc') for w in ('Regular','Bold')]
    ink,sub,green,orange = '#122e43','#395568','#006c62','#96450b'
    fig, axes = plt.subplots(1,3,figsize=(13.4,7.25))
    fig.subplots_adjust(left=.042,right=.985,bottom=.226,top=.807,wspace=.13)
    def note(x,y,s,sz,c=ink,strong=False,**args):
        fig.text(x,y,s,fontproperties=bold if strong else f,fontsize=sz,color=c,**args)
    note(.042,.929,'同一件工单，装多宽的货会改变复核顺序',21,ink,True)
    note(.042,.871,'固定其余布局，枚举三处桶位的 8 种组合。下图取其中同一种布局，X 和 Z 腾空，Y 有桶。',12,sub)
    labels=['空载半径 0.45 m','假设载件半径 0.60 m','假设载件半径 0.65 m']
    rules=['八种组合都能到 A','X、Y 至少一处腾空','X、Y 至少一处腾空，且 Z 腾空']
    for i, (ax, r) in enumerate(zip(axes,RADII)):
        case,mask,route,distance = examples[r]
        category=np.where(case.data!=0,2,np.where(mask,0,1))
        ax.imshow(category,origin='lower',extent=(-20,20,-20,20),interpolation='nearest',
                  cmap=ListedColormap(['#f7fafb','#d6e1e6','#41596a']),vmin=0,vmax=2)
        c=green if i<2 else orange
        ax.plot(*route.T,lw=2,color=c)
        all_points = {**POINTS,**out['xy']}
        for tag, p in all_points.items():
            x,y=p
            if tag in POINTS:
                ax.scatter(x,y,s=48,color=ink,zorder=5,edgecolor='white')
            else:
                ax.add_patch(plt.Circle((x,y),.52,edgecolor='#c73820',fill=False,lw=1.8,
                                        linestyle='solid' if tag=='Y' else 'dashed'))
            dx,dy=dict(X=(-13,-13),Y=(7,6),Z=(-3,10),P=(-3,8),A=(4,6))[tag]
            ax.annotate(tag,(x,y),xytext=(dx,dy),textcoords='offset points',fontweight='bold',
                        color=ink,fontsize=10,path_effects=[pe.withStroke(linewidth=2,foreground='white')])
        ax.set(xticks=[0,5,10,15],yticks=[-15,-10,-5,0,5],
               xlim=(-2.3,19.6),ylim=(-19.6,6.8))
        ax.tick_params(length=0,labelsize=8,colors=sub)
        ax.spines[:].set_visible(False)
        ax.set_title(labels[i]+'   /   %.2f m'%distance,fontproperties=bold,fontsize=12,color=ink,pad=10)
        ax.text(.5,-.115,rules[i],transform=ax.transAxes,ha='center',fontproperties=bold,fontsize=12,color=c)
    note(.042,.086,'P 为取件点，A 为原图 S0。图下的条件由全部 8 种组合给出。深色为障碍，浅灰蓝为净空不足，单位为米。',10.5,sub)
    note(.042,.041,'厂房 v3 叠加场景杂物的离线八邻接计算。给定圆形包络、固定余量和 5 cm 栅格，未加入人员、火区、运动控制或传感误差。',10.5,sub)
    fig.savefig(path,dpi=155)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plot', type=Path)
    args = parser.parse_args()
    data, paths = cases()
    if args.plot:
        plot(data,paths,args.plot)
    print(json.dumps(data,indent=2,allow_nan=False))
