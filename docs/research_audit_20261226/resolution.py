"""Re-rasterize the same projected primitives. Check grid sensitivity only.
Keep the nominal continuous coordinates, radii and annotation margin unchanged.
"""
from itertools import product
import importlib.util
import json
import math
import numpy as np
from scipy.ndimage import label

from drum import BASE, POINTS as DIRECT, SOURCE, MetricGrid, load, file_hash
from gates import VARIABLES, POINTS


def layer(objects, resolution, origin):
    # Same center rule as map_fire/rebuild.py. Limit work to a bounding square
    # around each obstacle. These masks are independently checked at 5 cm.
    n = round(40 / resolution)
    mask = np.zeros((n,n),bool)
    for ob in objects:
        if ob['kind']=='box' and ob['loc'][2]-ob['size'][2]/2>.60:
            continue
        cx,cy = ob['loc'][:2]
        d = ob['radius'] if ob['kind']=='cylinder' else math.hypot(*ob['size'][:2])/2
        left = max(0,int((cx-d-origin[0])/resolution)-2)
        right = min(n,int((cx+d-origin[0])/resolution)+3)
        low = max(0,int((cy-d-origin[1])/resolution)-2)
        high = min(n,int((cy+d-origin[1])/resolution)+3)
        y,x = np.ogrid[low:high,left:right]
        dx = origin[0]+(x+.5)*resolution-cx
        dy = origin[1]+(y+.5)*resolution-cy
        c,a = math.cos(ob['yaw']),math.sin(ob['yaw'])
        if ob['kind']=='cylinder':
            occ = dx*dx+dy*dy <= ob['radius']**2
        else:
            occ = ((np.abs(c*dx+a*dy)<=ob['size'][0]/2) & (np.abs(-a*dx+c*dy)<=ob['size'][1]/2))
        mask[low:high,left:right] |= occ
    return mask


def analyze():
    grid, meta = load(False)
    scene = json.loads(SOURCE.read_text())
    objs = scene['obstacles']
    bg = [t for i,t in enumerate(objs) if i not in VARIABLES]
    spec = importlib.util.spec_from_file_location('factory_raster', BASE / 'rebuild.py')
    rebuild = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(rebuild)
    assert np.array_equal(grid.data, rebuild.raster([o for o in objs if rebuild.prior_role(o)])*100)
    assert np.array_equal(layer(bg,.05,grid.origin), rebuild.raster(bg))
    for i in VARIABLES:
        assert np.array_equal(layer([objs[i]],.05,grid.origin), rebuild.raster([objs[i]]))
    flags = list(product((0,1),repeat=3))
    radii = [.45,.50,.55,.60,.65,.70]
    configs = [(.05,0.,0.),(.05,.5,0.),(.05,0.,.5),(.05,.5,.5),(.04,0.,0.),(.025,0.,0.)]
    results = []
    for resolution,ox,oy in configs:
        origin = [-20+ox*resolution,-20+oy*resolution,0.]
        background = layer(bg,resolution,origin)
        vars_ = [layer([objs[i]],resolution,origin) for i in VARIABLES]
        gates = {str(r):[] for r in radii}
        single = {str(r):[] for r in radii}
        for bits in flags:
            layout = background.copy()
            for bit,mask in zip(bits,vars_):
                if not bit:
                    layout |= mask
            case = MetricGrid(layout.astype(np.int8)*100,resolution,origin)
            for r in radii:
                comp,_ = label(case.safe_mask(r+meta['annotation_uncertainty_m']))
                def state(points):
                    p,a = (comp[case.cell(points[name])] for name in ('P','A'))
                    return 'x' if not p or not a else ('1' if p==a else '0')
                gates[str(r)].append(state(POINTS))
                if bits[1:]==(0,0):
                    single[str(r)].append(state(DIRECT))
            del case
        results.append(dict(resolution_m=resolution, origin=origin,
            first_P_to_G3={r:''.join(v) for r,v in single.items()},
            second_P_to_S0={r:''.join(v) for r,v in gates.items()}))
    base = results[0]
    assert base['second_P_to_S0']['0.45']=='11111111'
    assert base['second_P_to_S0']['0.6']=='00111111'
    assert base['second_P_to_S0']['0.65']=='00010101'
    assert base['first_P_to_G3']['0.6']=='01'
    return dict(scope='2D obstacle center sampling. Same continuous scene. Origin shift is in the grid only. '
                      'MTS grid margin varies by resolution. Finite sensitivity study, not a continuous collision oracle.',
                source_sha256=file_hash(SOURCE), map_revision=meta['map_version']['revision'],
                states=dict(zero='no grid route',one='grid route',x='invalid endpoint'),
                first_flags_absent_43=[0,1],second_flags_absent_43_44_216=[''.join(map(str,x)) for x in flags],
                margin_m=meta['annotation_uncertainty_m'], results=results)


if __name__ == '__main__':
    print(json.dumps(analyze(),indent=2,allow_nan=False))
