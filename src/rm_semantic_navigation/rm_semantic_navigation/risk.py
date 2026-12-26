"""Conservative semantic rasterization. Unknown geometry is never cleared."""
import math
import numpy as np
from .grounding import finite, alignment_margin


def rasterize(rows, width, height, resolution, origin, yaw=0., padding=.25):
    if width*height > 4000000 or width <= 0 or height <= 0 or resolution <= 0:
        raise ValueError('invalid risk grid dimensions')
    data = np.zeros((height,width),dtype=np.int16)
    c, s = math.cos(yaw), math.sin(yaw)
    ox, oy = origin
    active = []
    for row in rows:
        fact = row['fact']
        risk = finite(fact.get('risk', 0.))
        if not 0 <= risk <= 1:
            raise ValueError('invalid risk')
        value = 100 if risk >= .7 or fact.get('traversability') in ('avoid', 'blocked') else round(risk*98)
        if value <= 0:
            continue
        pad = padding + resolution/math.sqrt(2) + alignment_margin(row.get('alignment', {}))
        if row['kind'] == 'region':
            shape = fact['polygon']
            if not 3 <= len(shape) <= 128:
                raise ValueError('invalid risk polygon')
            xs, ys = [finite(p[0]) for p in shape], [finite(p[1]) for p in shape]
            bounds = (min(xs)-pad, min(ys)-pad, max(xs)+pad, max(ys)+pad)
        else:
            shape = list(map(finite, fact['pose']['position'][:2]))
            pad += finite(fact.get('radius', .35))
            if not .0 < pad <= 5.:
                raise ValueError('invalid entity radius')
            bounds = (shape[0]-pad, shape[1]-pad, shape[0]+pad, shape[1]+pad)
        active.append((row['kind'], shape, pad, value, bounds))
    for kind, shape, pad, value, (x0,y0,x1,y1) in active:
        corners = [(c*(x-ox)+s*(y-oy), -s*(x-ox)+c*(y-oy))
                   for x,y in ((x0,y0),(x1,y0),(x0,y1),(x1,y1))]
        ix0, iy0 = max(0,math.floor(min(p[0] for p in corners)/resolution)), max(0,math.floor(min(p[1] for p in corners)/resolution))
        ix1, iy1 = min(width,math.ceil(max(p[0] for p in corners)/resolution)), min(height,math.ceil(max(p[1] for p in corners)/resolution))
        if ix1<=ix0 or iy1<=iy0:continue
        iy,ix=np.mgrid[iy0:iy1,ix0:ix1]
        gx,gy=(ix+.5)*resolution,(iy+.5)*resolution
        x,y=ox+c*gx-s*gy,oy+s*gx+c*gy
        if kind=='region':
            inside=np.zeros(x.shape,dtype=bool);distance=np.full(x.shape,np.inf)
            for (ax,ay),(bx,by) in zip(shape,shape[1:]+shape[:1]):
                if ay!=by:inside ^= ((ay>y)!=(by>y))&(x<(bx-ax)*(y-ay)/(by-ay)+ax)
                dx,dy=bx-ax,by-ay
                u=np.clip(((x-ax)*dx+(y-ay)*dy)/(dx*dx+dy*dy),0.,1.) if dx or dy else 0.
                distance=np.minimum(distance,np.hypot(x-ax-u*dx,y-ay-u*dy))
            hit=inside|(distance<=pad)
        else:hit=np.hypot(x-shape[0],y-shape[1])<=pad
        window=data[iy0:iy1,ix0:ix1]
        window[hit]=np.maximum(window[hit],value)
    return data.ravel().tolist()
