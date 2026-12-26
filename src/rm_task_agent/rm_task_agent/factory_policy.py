"""Bounded factory patrol policy; all coordinates come from the bound MTS map."""
import math
import weakref
import numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra
from rm_mts_map.metric import polygon_margin
from rm_mts_map.model import polygon_mask

_DISTANCE_CACHE=weakref.WeakKeyDictionary()


class ObservedStartBlocked(ValueError):
    """Current observations overlap the robot's required clearance."""


def reachable_distances(model,start,scene,now):
    """Compiled four-connected geodesic ranking, without blocking ROS callbacks.

    This is a destination-ranking aid. The live gateway still performs the
    full current topology, risk and Nav2 path checks before any motion.
    """
    mask=model.mask.copy()
    for region in scene.get('regions',[]):
        if region.get('dynamic') and region.get('risk',0)>=.7:
            mask &= ~polygon_mask(model.grid,region['polygon'],model.envelope+.04)
    for record in scene.get('entities',[]):
        if record.get('risk',0)<.7 or record.get('label')=='fire':continue
        if record.get('persistence_policy')!='observed_free_space' and not 0<=now-record.get('observed_at',-1e10)<1.:continue
        x,y=record['pose']['position'][:2];radius=record.get('radius',.4)+model.envelope+.04
        row,col=model.grid.cell([x,y]);extent=math.ceil(radius/model.grid.resolution)+2
        r0,r1=max(0,row-extent),min(mask.shape[0],row+extent+1)
        c0,c1=max(0,col-extent),min(mask.shape[1],col+extent+1)
        if r0>=r1 or c0>=c1:continue
        rr,cc=np.indices((r1-r0,c1-c0));gx=(cc+c0+.5)*model.grid.resolution;gy=(rr+r0+.5)*model.grid.resolution
        wx=model.grid.origin[0]+model.grid.c*gx-model.grid.s*gy
        wy=model.grid.origin[1]+model.grid.s*gx+model.grid.c*gy
        mask[r0:r1,c0:c1] &= (wx-x)**2+(wy-y)**2>(radius+model.grid.resolution/math.sqrt(2))**2
    cell=model.grid.cell(start)
    if not mask[cell]:raise ObservedStartBlocked('当前位置与观测障碍净空重叠，等待实际清空后继续')
    cached=_DISTANCE_CACHE.get(model)
    if cached is None or not np.array_equal(cached['mask'],mask):
        h,w=mask.shape;index=np.arange(h*w).reshape(h,w)
        horizontal=mask[:,:-1]&mask[:,1:];vertical=mask[:-1,:]&mask[1:,:]
        source=np.concatenate((index[:,:-1][horizontal],index[:-1,:][vertical]))
        target=np.concatenate((index[:,1:][horizontal],index[1:,:][vertical]))
        graph=csr_matrix((np.ones(len(source)),(source,target)),shape=(h*w,h*w))
        cached=dict(mask=mask,graph=graph,cell=None);_DISTANCE_CACHE[model]=cached
    if cached['cell']!=cell:
        cached['distances']=dijkstra(cached['graph'],directed=False,indices=cell[0]*model.grid.width+cell[1],
            unweighted=True).reshape(model.mask.shape)*model.grid.resolution
        cached['cell']=cell
    return cached['distances']


def fire_regions(scene):
    return {rid for hazard in scene.get('regions',[]) if hazard.get('label')=='fire_hazard'
            for rid in hazard.get('region_ids',[])}


def point_clear(model,point,scene,now):
    if not model.mask[model.grid.cell(point)]:return False
    for region in scene.get('regions',[]):
        if region.get('dynamic') and region.get('risk',0)>=.7:
            stand_off=.35 if region.get('label')=='fire_hazard' else .04
            if polygon_margin(*point,region['polygon'])>=-model.envelope-stand_off:return False
    for record in scene.get('entities',[]):
        if record.get('risk',0)<.7 or record.get('label')=='fire':continue
        retained=record.get('persistence_policy')=='observed_free_space'
        if not retained and not 0<=now-record.get('observed_at',-1e10)<1.:continue
        if math.dist(point,record['pose']['position'][:2])<record.get('radius',.4)+model.envelope+.04:return False
    return True


def candidates(model,region_id,scene,now,start,excluded=(),navigation_clear=None):
    """Nearest safe observation node inside the region, anchor breaks ties.

    This selects observation destinations, not whole-region coverage paths.
    Every selected destination still goes through the live MTS/Nav2 gateway.
    """
    region=model.records[region_id];preferred=model.graph['region_nodes'].get(region_id)
    choices=[];distances=reachable_distances(model,start,scene,now)
    for key,node in model.nodes.items():
        point=node['position']
        distance=float(distances[tuple(node['cell'])])
        if not math.isfinite(distance):continue
        if any(math.dist(point,other)<.5 for other in excluded):continue
        if polygon_margin(*point,region['polygon'])<model.envelope:continue
        if not point_clear(model,point,scene,now):continue
        if navigation_clear is not None and not navigation_clear(point):continue
        # A region inspection does not require trekking to its geometric
        # center through dense incident cargo. Prefer a reachable observation
        # destination; preserve the authored anchor when distances are equal.
        score=(distance,key!=preferred)
        choices.append((score,key,point,distance))
    choices.sort()
    result=[]
    for _,key,point,distance in choices[:4]:
        result.append(dict(region_id=region_id,node_id=key,point=list(point),length_m=distance))
        if len(result)>=4:break
    return result


def reorder(model,remaining,scene,start,now,navigation_clear=None):
    affected=fire_regions(scene);scored=[]
    for index,rid in enumerate(remaining):
        options=candidates(model,rid,scene,now,start,navigation_clear=navigation_clear)
        distance=options[0]['length_m'] if options else float('inf')
        scored.append((rid in affected,not bool(options),distance,index,rid))
    return [entry[-1] for entry in sorted(scored)]
