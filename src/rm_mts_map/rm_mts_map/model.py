"""Authoritative MTS model, safe routing, closures, and legacy scene bridge."""
import copy
import heapq
import math
import re

import numpy as np

from .metric import digest, finite, polygon_margin, validate_polygon
from .topology import extract, flood, trace


ID = re.compile(r'[A-Za-z0-9_-]{1,80}')


def identifier(value):
    if not isinstance(value,str) or not ID.fullmatch(value):
        raise ValueError('IDs require 1..80 ASCII letters/digits/underscores/hyphens')
    return value


def polygon_mask(grid, polygon, padding=0.):
    rows,cols=np.indices(grid.data.shape)
    gx,gy=(cols+.5)*grid.resolution,(rows+.5)*grid.resolution
    x=grid.origin[0]+grid.c*gx-grid.s*gy
    y=grid.origin[1]+grid.s*gx+grid.c*gy
    inside=np.zeros(grid.data.shape,dtype=bool)
    distance=np.full(grid.data.shape,np.inf)
    for (ax,ay),(bx,by) in zip(polygon,polygon[1:]+polygon[:1]):
        if ay != by:
            inside ^= ((ay>y)!=(by>y)) & (x<(bx-ax)*(y-ay)/(by-ay)+ax)
        dx,dy=bx-ax,by-ay
        u=np.clip(((x-ax)*dx+(y-ay)*dy)/(dx*dx+dy*dy),0,1)
        distance=np.minimum(distance,np.hypot(x-ax-u*dx,y-ay-u*dy))
    if padding<0:
        return inside & (distance >= -padding+grid.resolution/math.sqrt(2))
    return inside | (distance <= padding+grid.resolution/math.sqrt(2))


def annotations(raw, grid, pcd_hash):
    if not isinstance(raw,dict) or raw.get('frame_id') != 'map':
        raise ValueError('annotations must be authored directly in the map frame')
    result=copy.deepcopy(raw)
    identifier(result.get('map_id'))
    binding=result.get('binding',{})
    if binding.get('metric_revision') != grid.revision:
        raise ValueError('annotation metric_revision does not match the selected map')
    if not pcd_hash or binding.get('pcd_sha256') != pcd_hash:
        raise ValueError('annotation PCD binding does not match the selected PCD')
    uncertainty=finite(binding.get('position_uncertainty_m',.05))
    if not 0 <= uncertainty <= .3:
        raise ValueError('annotation uncertainty must be in [0,.3] m')
    if binding.get('method') != 'map_native_annotations':
        raise ValueError('annotation binding method must be map_native_annotations')
    all_ids=set()
    for kind in ('regions','portals','entities'):
        records=result.setdefault(kind,[])
        if not isinstance(records,list) or len(records)>128:
            raise ValueError('at most 128 records per annotation kind')
        for record in records:
            rid=identifier(record.get('id'))
            if rid in all_ids:raise ValueError('duplicate annotation ID')
            all_ids.add(rid)
            if not isinstance(record.get('label'),str) or not 1<=len(record['label'])<=100:
                raise ValueError('annotation label required')
            aliases=record.setdefault('aliases',[])
            if not isinstance(aliases,list) or len(aliases)>32 or any(not isinstance(a,str) or not 1<=len(a)<=100 for a in aliases):
                raise ValueError('invalid aliases')
            record['risk']=finite(record.get('risk',0.))
            if not 0<=record['risk']<=1:raise ValueError('invalid annotation risk')
            if record.get('traversability','normal') not in ('normal','preferred','cautious','avoid','blocked'):
                raise ValueError('invalid traversability')
            record.setdefault('traversability','normal')
            if kind=='entities':
                position=record.get('position')
                if not isinstance(position,list) or len(position)!=3:
                    raise ValueError('static entities require map-frame XYZ position')
                record['position']=[finite(v) for v in position]
                record['radius']=finite(record.get('radius',0))
                if not 0<record['radius']<=2 or record.get('dynamic',False):
                    raise ValueError('registered entities require a bounded radius and static state')
                continue
            record['polygon']=validate_polygon(record['polygon'])
            if kind=='portals':
                if len(record['position'])!=2:raise ValueError('portal requires XY position')
                record['position']=[finite(v) for v in record['position']]
                if polygon_margin(*record['position'],record['polygon'])<0:
                    raise ValueError('portal position must lie inside its gate polygon')
                record['gate_polygon']=validate_polygon(record.get('gate_polygon',record['polygon']))
    if not result['regions']:raise ValueError('at least one semantic region required')
    for record in result['regions']:
        for other in record.get('adjacent_to',[]):
            if other not in all_ids:raise ValueError('unknown semantic relation endpoint')
    return result


class MTSMap:
    def __init__(self, grid, semantic, pcd_hash, robot_radius=.45, spacing=1.5):
        self.grid=grid
        self.semantic=annotations(semantic,grid,pcd_hash)
        self.map_id=self.semantic['map_id']
        self.pcd_hash=pcd_hash
        self.radius=finite(robot_radius)
        if not 0<self.radius<=2.:raise ValueError('invalid robot radius')
        self.uncertainty=finite(self.semantic['binding'].get('position_uncertainty_m',.05))
        self.envelope=self.radius+self.uncertainty
        self.base_mask=grid.safe_mask(self.envelope)
        self.region_interiors={r['id']:polygon_mask(grid,r['polygon'],-self.envelope)
                               for r in self.semantic['regions']}
        for region in self.semantic['regions']:
            if region['traversability'] in ('avoid','blocked') or region['risk']>=.7:
                self.base_mask &= ~polygon_mask(grid,region['polygon'],self.envelope)
        self.spacing=spacing
        self.graph=extract(grid,self.base_mask,self.semantic['regions'],self.semantic['portals'],spacing,self.envelope)
        self.nodes={n['id']:n for n in self.graph['nodes']}
        self.records={r['id']:r for r in self.semantic['regions']+self.semantic['portals']+self.semantic['entities']}
        self.closed=set()
        self.closure_masks={p['id']:polygon_mask(grid,p['gate_polygon'],self.envelope) for p in self.semantic['portals']}
        self._update()

    def _update(self, rebuild=False):
        self.mask=self.base_mask.copy()
        for rid in self.closed:self.mask &= ~self.closure_masks[rid]
        if rebuild:
            self.graph=extract(self.grid,self.mask,self.semantic['regions'],
                [p for p in self.semantic['portals'] if p['id'] not in self.closed],self.spacing,self.envelope)
            self.nodes={n['id']:n for n in self.graph['nodes']}
        self.graph['entity_nodes']={}
        for entity in self.semantic['entities']:
            center=entity['position'][:2]
            lower=entity['radius']+self.envelope+.25
            options=[(math.dist(n['position'],center),nid) for nid,n in self.nodes.items()
                if self.mask[tuple(n['cell'])] and lower<=math.dist(n['position'],center)<=lower+2.]
            self.graph['entity_nodes'][entity['id']]=min(options)[1] if options else None
        self.active_edges=[]
        for edge in self.graph['edges']:
            try:self.grid.validate_path(edge['path'],self.mask)
            except ValueError:continue
            self.active_edges.append(edge)
        self.version=dict(map_uuid=digest(dict(map_id=self.map_id,frame='map',pcd=self.pcd_hash)),
            metric_revision=self.grid.revision,semantic_revision=digest(self.semantic),
            topology_revision=digest(dict(graph=self.graph,closed=sorted(self.closed))))
        self.version['revision']=digest(self.version)

    def check_version(self, expected):
        if expected is not None and expected != self.version:
            raise ValueError('MTS map version changed; retrieve and plan again')

    def close_portal(self, portal_id, blocked, expected):
        if expected is None:raise ValueError('portal changes require the exact current map version')
        self.check_version(expected)
        if portal_id not in self.closure_masks or type(blocked) is not bool:
            raise ValueError('unknown portal or nonboolean blocked state')
        original=self.closed.copy()
        if blocked:self.closed.add(portal_id)
        else:self.closed.discard(portal_id)
        if self.closed==original:return
        try:self._update(rebuild=True)
        except Exception:
            self.closed=original
            self._update(rebuild=True)
            raise

    def match(self, target):
        if not isinstance(target,str) or not 1<=len(target)<=128:
            raise ValueError('target name/id required')
        records=[r for r in self.records.values() if target.casefold() in
            [v.casefold() for v in [r['id'],r['label']]+r['aliases']]]
        if len(records)!=1:raise ValueError('target absent or ambiguous; use a unique ID')
        return records[0]

    def route(self, start, target=None, goal=None, forbidden_regions=None, blocked_mask=None):
        mask=self.mask.copy()
        if blocked_mask is not None:mask &= ~blocked_mask
        forbidden_regions=forbidden_regions or []
        if not isinstance(forbidden_regions,list) or len(forbidden_regions)>128:
            raise ValueError('invalid forbidden_regions')
        for name in forbidden_regions:
            record=self.match(name)
            if 'polygon' not in record:raise ValueError('forbidden_regions must reference regions/portals')
            mask &= ~polygon_mask(self.grid,record['polygon'],self.envelope)
        start_cell=self.grid.cell(start)
        if not mask[start_cell]:raise ValueError('start lacks known-free robot clearance')
        _,ds,ps=flood(mask,[start_cell])
        target_record=self.match(target) if target is not None else None
        if target_record:
            if target_record['id'] in self.closed:raise ValueError('target portal is closed')
            anchors={**self.graph['region_nodes'],**self.graph['portal_nodes'],**self.graph['entity_nodes']}
            anchor=anchors.get(target_record['id'])
            if not anchor:raise ValueError('target has no safe semantic anchor')
            goal=self.nodes[anchor]['position']
            if target_record['id'] in self.graph['region_nodes']:
                if polygon_margin(*start,target_record['polygon'])>=self.envelope:
                    goal=list(start)
                else:
                    rows,cols=np.where(mask & self.region_interiors[target_record['id']] & np.isfinite(ds))
                    if len(rows):
                        index=int(np.argmin(ds[rows,cols]));goal=self.grid.world((int(rows[index]),int(cols[index])))
        if goal is None:raise ValueError('target or XY goal required')
        goal_cell=self.grid.cell(goal)
        if not mask[goal_cell]:raise ValueError('goal lacks known-free robot clearance')
        # Endpoints connect through exact free cells. Never snap an arbitrary
        # point to a nearest node across a wall. The compressed graph is used
        # for the interior route; connectors include the original XY endpoint.
        if not np.isfinite(ds[goal_cell]):raise ValueError('target is physically disconnected or closed')
        if start_cell==goal_cell:
            path=[list(start),list(goal)];self.grid.validate_path(path,mask)
            return dict(reachable=True,node_ids=[],edge_ids=[],path=path,length_m=math.dist(start,goal),
                target_id=target_record['id'] if target_record else None,map_version=copy.deepcopy(self.version),frame_id='map')
        _,dg,pg=flood(mask,[goal_cell])
        adjacent={nid:[] for nid in self.nodes}
        for edge in self.active_edges:
            try:self.grid.validate_path(edge['path'],mask)
            except ValueError:continue
            adjacent[edge['source']].append((edge['target'],edge,False))
            adjacent[edge['target']].append((edge['source'],edge,True))
        # Multiple locally reachable connectors avoid arbitrary nearest-node
        # choices. Their distance is geodesic and cannot cross a closed gate.
        starts=sorted((float(ds[tuple(n['cell'])]),nid) for nid,n in self.nodes.items()
                      if np.isfinite(ds[tuple(n['cell'])]))[:8]
        ends={nid:d for d,nid in sorted((float(dg[tuple(n['cell'])]),nid) for nid,n in self.nodes.items()
                         if np.isfinite(dg[tuple(n['cell'])]))[:8]}
        costs={nid:d for d,nid in starts};previous={};queue=[(d,nid) for d,nid in starts]
        heapq.heapify(queue)
        while queue:
            cost,nid=heapq.heappop(queue)
            if cost!=costs[nid]:continue
            for other,edge,reverse in adjacent[nid]:
                new=cost+edge['length_m']/self.grid.resolution
                if new<costs.get(other,float('inf')):
                    costs[other]=new;previous[other]=(nid,edge,reverse)
                    heapq.heappush(queue,(new,other))
        options=[(cost+ends[nid],nid) for nid,cost in costs.items() if nid in ends]
        if not options:raise ValueError('no current topological route')
        finish=min(options)[1]
        sequence=[finish];segments=[];edge_ids=[]
        while finish in previous:
            other,edge,reverse=previous[finish]
            segments.append(list(reversed(edge['path'])) if reverse else edge['path'])
            edge_ids.append(edge['id']);sequence.append(other);finish=other
        sequence.reverse();segments.reverse();edge_ids.reverse()
        first_cell=tuple(self.nodes[sequence[0]]['cell'])
        last_cell=tuple(self.nodes[sequence[-1]]['cell'])
        path=[list(map(finite,start))]+[self.grid.world(c) for c in reversed(trace(first_cell,ps))]
        for segment in segments:path.extend(segment[1:])
        path.extend(self.grid.world(c) for c in trace(last_cell,pg)[1:])
        path.append(list(map(finite,goal)))
        self.grid.validate_path(path,mask)
        return dict(reachable=True,node_ids=sequence,edge_ids=edge_ids,path=path,
            target_id=target_record['id'] if target_record else None,
            length_m=sum(math.dist(a,b) for a,b in zip(path,path[1:])),
            map_version=copy.deepcopy(self.version),frame_id='map')

    def query(self, request, blocked_mask=None):
        if not isinstance(request,dict):raise ValueError('query must be an object')
        self.check_version(request.get('expected_version'))
        op=request.get('operation','regions')
        if op=='route':
            return self.route(request['start'],request.get('target'),request.get('goal'),request.get('forbidden_regions'),blocked_mask)
        if op=='validate_path':
            mask=self.mask if blocked_mask is None else self.mask & ~blocked_mask
            self.grid.validate_path(request['path'],mask)
            return dict(valid=True,map_version=copy.deepcopy(self.version))
        if op=='locate':
            point=[finite(v) for v in request['point']]
            if len(point)!=2:raise ValueError('point requires XY')
            return dict(regions=[r['id'] for r in self.semantic['regions'] if polygon_margin(*point,r['polygon'])>=0])
        if op=='relations':
            record=self.match(request['target'])
            center=record.get('position')
            if center is None:center=np.mean(record['polygon'],axis=0).tolist()
            return dict(target_id=record['id'],inside=[r['id'] for r in self.semantic['regions']
                if r['id']!=record['id'] and polygon_margin(*center[:2],r['polygon'])>=0],
                adjacent_to=record.get('adjacent_to',[]),
                note='Containment is geometric; adjacency is an authored semantic relation, not proof of a traversable edge')
        if op=='near':
            record=self.match(request['target'])
            anchors={**self.graph['region_nodes'],**self.graph['portal_nodes'],**self.graph['entity_nodes']}
            nid=anchors.get(record['id'])
            if not nid:raise ValueError('target has no safe anchor')
            radius=finite(request.get('radius_m',2.))
            if not 0<radius<=5:raise ValueError('near radius must be in (0,5] m')
            center=record.get('position',self.nodes[nid]['position'])[:2]
            points=sorted((math.dist(n['position'],center),n['id']) for n in self.nodes.values()
                if self.mask[tuple(n['cell'])] and math.dist(n['position'],center)<=radius)
            return dict(target_id=record['id'],candidates=[dict(node_id=nid,position=self.nodes[nid]['position'],distance_m=d)
                for d,nid in points[:20]],note='Candidates require current route and Nav2 validation before execution')
        if op=='neighbors':
            record=self.match(request['target'])
            nid={**self.graph['region_nodes'],**self.graph['portal_nodes'],**self.graph['entity_nodes']}.get(record['id'])
            return dict(target_id=record['id'],node_id=nid,neighbors=[
                e['target'] if e['source']==nid else e['source'] for e in self.active_edges if nid in (e['source'],e['target'])])
        if op in ('regions','entities'):
            records=self.semantic['entities'] if op=='entities' else self.semantic['regions']+self.semantic['portals']
            if request.get('target') is not None:records=[self.match(request['target'])]
            return dict(records=[dict(copy.deepcopy(r),node_id={**self.graph['region_nodes'],**self.graph['portal_nodes'],**self.graph['entity_nodes']}.get(r['id']),
                closed=r['id'] in self.closed) for r in records])
        raise ValueError('unsupported MTS query operation')

    def snapshot(self, now, valid=True, reason=''):
        sec=math.floor(now)
        alignment=dict(valid=bool(valid),method='map_native_annotations',
            binding_verified=True,metric_revision=self.grid.revision,
            quality=dict(type='declared_map_frame_uncertainty',position_uncertainty_m=self.uncertainty),
            reason=reason)
        regions=[]
        for record in self.semantic['regions']+self.semantic['portals']:
            region=copy.deepcopy(record)
            region.update(dynamic=False,source='map_native_annotation',
                topology_node_id={**self.graph['region_nodes'],**self.graph['portal_nodes']}.get(record['id']),
                knowledge_revision=self.version['semantic_revision'])
            if record['id'] in self.closed:
                region.update(risk=1.,traversability='blocked',polygon=copy.deepcopy(record['gate_polygon']))
            regions.append(region)
        entities=[]
        for record in self.semantic['entities']:
            entity=copy.deepcopy(record)
            entity.update(dynamic=False,visible=True,source='map_native_static_object',
                pose=dict(position=entity['position'],orientation=[0.,0.,0.,1.]),
                topology_node_id=self.graph['entity_nodes'].get(entity['id']),
                visibility_semantics='registered_static_knowledge_not_camera_visibility')
            entities.append(entity)
        return dict(schema_version='1.1',map_id=self.map_id,frame_id='map',
            source='mts_map_registered_static_knowledge',map_version=copy.deepcopy(self.version),
            stamp=dict(sec=sec,nanosec=int((now-sec)*1e9)),alignment=alignment,
            regions=regions,entities=entities)

    def graph_snapshot(self):
        graph=copy.deepcopy(self.graph)
        active={e['id'] for e in self.active_edges}
        for edge in graph['edges']:edge['available']=edge['id'] in active
        graph.update(map_id=self.map_id,map_version=copy.deepcopy(self.version),closed_portals=sorted(self.closed))
        return graph
