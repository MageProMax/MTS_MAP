"""Connectivity-preserving geodesic Voronoi compression of known-free cells.

Every edge contains a real four-connected cell path, never a straight chord
between nearby rooms. Every traversable component receives at least one seed.
"""
import heapq
import math

import numpy as np
from scipy import ndimage
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

from .metric import finite, polygon_margin


NEIGHBORS = ((-1,0),(0,-1),(0,1),(1,0))


def flood(mask, seeds, stop=None):
    height,width = mask.shape
    if len(seeds)==1 and stop is None:
        # Live routes require two complete single-source distance fields.
        # Run the SAME four-connected unit-cost search in compiled code;
        # the Python heap monopolized CPU for seconds in the 800x800 factory,
        # delaying fresh perception and /clock callbacks during preflight.
        r,c=seeds[0]
        if not mask[r,c]:raise ValueError('seed outside traversable space')
        index=np.arange(height*width).reshape(mask.shape)
        horizontal=mask[:,:-1]&mask[:,1:];vertical=mask[:-1,:]&mask[1:,:]
        source=np.concatenate((index[:,:-1][horizontal],index[:-1,:][vertical]))
        target=np.concatenate((index[:,1:][horizontal],index[1:,:][vertical]))
        graph=csr_matrix((np.ones(len(source)),(source,target)),shape=(height*width,height*width))
        distance,parent=dijkstra(graph,directed=False,indices=r*width+c,unweighted=True,return_predecessors=True)
        parent[parent<0]=-1
        distance=distance.reshape(mask.shape);parent=parent.reshape(mask.shape)
        owner=np.where(np.isfinite(distance),0,-1).astype(np.int32)
        return owner,distance,parent
    owner = np.full(mask.shape,-1,dtype=np.int32)
    distance = np.full(mask.shape,np.inf)
    parent = np.full(mask.shape,-1,dtype=np.int32)
    queue = []
    for i,(r,c) in enumerate(seeds):
        if not mask[r,c]:
            raise ValueError('seed outside traversable space')
        owner[r,c]=i;distance[r,c]=0.;heapq.heappush(queue,(0.,i,r,c))
    while queue:
        cost,i,r,c = heapq.heappop(queue)
        if cost != distance[r,c] or i != owner[r,c]:
            continue
        if stop is not None and (r,c) == stop:
            break
        for dr,dc in NEIGHBORS:
            nr,nc=r+dr,c+dc
            if 0<=nr<height and 0<=nc<width and mask[nr,nc] and cost+1<distance[nr,nc]:
                distance[nr,nc]=cost+1;owner[nr,nc]=i;parent[nr,nc]=r*width+c
                heapq.heappush(queue,(cost+1,i,nr,nc))
    return owner,distance,parent


def trace(cell, parent):
    width = parent.shape[1]
    path = [cell]
    while parent[cell] >= 0:
        cell = divmod(int(parent[cell]),width)
        path.append(cell)
    return path


def region_anchor(grid, mask, region, margin):
    points = np.argwhere(mask)
    center = np.mean(region['polygon'],axis=0)
    best = None
    for r,c in points:
        p=grid.world((int(r),int(c)))
        if polygon_margin(*p,region['polygon']) >= margin:
            score=(math.dist(p,center),-float(grid.clearance[r,c]),int(r),int(c))
            if best is None or score < best[0]:
                best=(score,(int(r),int(c)))
    return best[1] if best else None


def extract(grid, mask, regions, portals, spacing=1.5, radius=.45):
    spacing=finite(spacing)
    if not .3 <= spacing <= 10.:
        raise ValueError('node_spacing_m must be in [.3,10]')
    components,count = ndimage.label(mask)
    if not count:
        raise ValueError('no robot-clear known-free space')
    seeds=[];names={};region_nodes={};portal_nodes={}
    def add(cell, name=None):
        if cell not in names:
            if len(seeds)>=4096:
                raise ValueError('topology exceeds 4096 seeds; increase node spacing')
            names[cell]=name or f'n_{cell[0]}_{cell[1]}'
            seeds.append(cell)
        return names[cell]
    for region in regions:
        cell=region_anchor(grid,mask,region,radius)
        region_nodes[region['id']]=add(cell,'region_'+region['id']) if cell else None
    for portal in portals:
        cell=grid.cell(portal['position'])
        if not mask[cell]:
            raise ValueError('portal has insufficient clearance: '+portal['id'])
        portal_nodes[portal['id']]=add(cell,'portal_'+portal['id'])
    stride=max(1,round(spacing/grid.resolution))
    for r in range(stride//2,grid.height,stride):
        for c in range(stride//2,grid.width,stride):
            if mask[r,c]:add((r,c))
    represented={int(components[cell]) for cell in seeds}
    for component in range(1,count+1):
        if component not in represented:
            rows,cols=np.where(components==component)
            index=int(np.argmax(grid.clearance[rows,cols]))
            add((int(rows[index]),int(cols[index])))
    owner,distance,parent=flood(mask,seeds)
    candidates={}
    for dr,dc in ((0,1),(1,0)):
        aa=owner[:grid.height-dr,:grid.width-dc]
        bb=owner[dr:,dc:]
        rows,cols=np.where((aa>=0)&(bb>=0)&(aa!=bb))
        for r,c in zip(rows.tolist(),cols.tolist()):
            a,b=(r,c),(r+dr,c+dc)
            i,j=int(owner[a]),int(owner[b])
            if i>j:i,j=j,i;a,b=b,a
            key=(i,j);cost=float(distance[a]+distance[b]+1)
            value=(cost,a,b)
            if key not in candidates or value<candidates[key]:candidates[key]=value
    nodes=[]
    for cell in seeds:
        position=grid.world(cell)
        memberships=[r['id'] for r in regions if polygon_margin(*position,r['polygon'])>=0]
        nodes.append(dict(id=names[cell],cell=list(cell),position=position,
            component=int(components[cell]),region_ids=memberships,
            clearance_m=float(grid.clearance[cell]),kind='waypoint'))
    edges=[]
    for (i,j),(_,a,b) in sorted(candidates.items()):
        cells=list(reversed(trace(a,parent)))+trace(b,parent)
        path=[grid.world(cell) for cell in cells]
        # Paths remain unsimplified: every collision/closure check includes the
        # actual grid traversal, and cannot shortcut a wall or a bend.
        clearance=min(float(grid.clearance[cell]) for cell in cells)
        edges.append(dict(id='edge_'+digest_ids(nodes[i]['id'],nodes[j]['id']),
            source=nodes[i]['id'],target=nodes[j]['id'],path=path,
            length_m=(len(cells)-1)*grid.resolution,min_clearance_m=clearance,
            available_width_lower_bound_m=2*clearance))
    degree={n['id']:0 for n in nodes}
    for edge in edges:
        degree[edge['source']]+=1;degree[edge['target']]+=1
    for node in nodes:
        node['degree']=degree[node['id']]
        node['kind']='junction' if node['degree']>=3 else 'passage'
        if node['id'] in portal_nodes.values():node['kind']='annotated_portal'
        elif node['id'] in region_nodes.values():node['kind']='region_anchor'
    return dict(algorithm='geodesic_voronoi_4_connected_v1',nodes=nodes,edges=edges,
                region_nodes=region_nodes,portal_nodes=portal_nodes,
                components=count,safe_cells=int(mask.sum()),node_spacing_m=spacing,
                robot_radius_m=radius)


def digest_ids(a,b):
    import hashlib
    return hashlib.sha256((a+'|'+b).encode()).hexdigest()[:20]


def cell_path(mask, start, end):
    """Exact four-connected connector; no nearest-node snap across obstacles."""
    _,distance,parent=flood(mask,[start],end)
    if not np.isfinite(distance[end]):
        raise ValueError('no connected route')
    return list(reversed(trace(end,parent)))
