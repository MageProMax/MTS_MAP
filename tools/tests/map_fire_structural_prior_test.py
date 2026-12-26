#!/usr/bin/python3
"""Verify structural-only prior geometry in PCD, occupancy, MTS and full world.

Run through tools/run_system_ros.sh. No navigation process is needed here.
"""
import importlib.util
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image
from matplotlib.path import Path as Polygon
from scipy.spatial import cKDTree
from scipy.ndimage import label
from rm_mts_map.bundle import load_bundle
from rm_mts_map.metric import load_map,file_hash
from rm_mts_map.online import OnlineSemantics

ROOT=Path(__file__).resolve().parents[2]
BASE=ROOT/'src/rm_bnrobot_nav/maps/map_fire'


def main():
    spec=importlib.util.spec_from_file_location('rebuild_fire',BASE/'rebuild.py')
    rebuild=importlib.util.module_from_spec(spec);spec.loader.exec_module(rebuild)
    metadata=json.loads((BASE/'metadata.json').read_text())
    kept=metadata['retained_obstacles'];removed=metadata['removed_obstacles']
    assert len(kept)==66 and len(removed)==251
    assert all(rebuild.prior_role(s) for s in kept)
    assert all(rebuild.prior_role(s) is None for s in removed)
    assert len([s for s in kept if s['name'].startswith('Freight_')])==4
    assert len([s for s in kept if s['name'].startswith('ROOM_')])==16
    mask=rebuild.raster(kept)
    actual=np.asarray(Image.open(BASE/'map.pgm'))[::-1]==0
    np.testing.assert_array_equal(actual,mask)
    old=np.asarray(Image.open(ROOT/'tools/tests/fixtures/factory/prior_v2.pgm'))[::-1]==0
    assert not (actual & ~old).any()
    freed=int((old & ~actual).sum());assert freed>15000
    grid,sources=load_map(BASE/'map.yaml')
    assert grid.width==800 and grid.height==800 and grid.resolution==.05 and grid.origin==[-20.,-20.,0.]
    assert not (grid.data<0).any()
    assert mask[0].all() and mask[-1].all() and mask[:,0].all() and mask[:,-1].all()
    with (BASE/'map.pcd').open('rb') as stream:
        header=[]
        while True:
            line=stream.readline();assert line,'missing PCD binary header'
            header.append(line.decode().strip())
            if line.startswith(b'DATA '):break
        data=np.frombuffer(stream.read(),dtype='<f4').reshape(-1,8)
    assert len(data)==metadata['pcd_points'] and np.isfinite(data).all()
    assert 'FIELDS x y z intensity normal_x normal_y normal_z curvature' in header
    np.testing.assert_allclose(np.linalg.norm(data[:,4:7],axis=1),1.,atol=1e-5)
    xyz=data[:,:3];tree=cKDTree(xyz)
    # Independent surface probes ensure every retained primitive is represented.
    coverage=[]
    for s in [dict(name='floor',kind='box',size=[40,40,.3],loc=[0,0,-.15],yaw=0)]+kept:
        if s['kind']=='box':
            half=np.array(s['size'])/2
            probes=np.array([np.eye(3)[axis]*half[axis]*sign for axis in range(3) for sign in [-1,1]])
        elif s['kind']=='cylinder':
            angles=np.arange(16)*math.pi/8
            probes=np.array([[s['radius']*math.cos(a),s['radius']*math.sin(a),z]
                             for a in angles for z in [-s['height']/2,0,s['height']/2]])
        else:
            length,width,height=s['size']
            probes=np.array([[-length/2,-width/2,0],[-length/2,width/2,0],
                             [length/2,-width/2,0],[length/2,width/2,0],
                             [length/2,-width/2,height],[length/2,width/2,height],[0,0,height/2]])
        c,a=math.cos(s['yaw']),math.sin(s['yaw']);rotation=np.array([[c,-a,0],[a,c,0],[0,0,1]])
        distances=tree.query(probes@rotation.T+s['loc'])[0]
        assert max(distances)<.036,(s['name'],max(distances))
        coverage.append(dict(name=s['name'],max_probe_distance_m=float(max(distances))))
    # A removed object cannot leave above-floor PCD points in its former volume.
    # Overlap with an independently retained solid is allowed, never erased.
    def inside(points,s,tolerance=1e-5):
        p=points-np.asarray(s['loc']);c,a=math.cos(s['yaw']),math.sin(s['yaw'])
        if s['kind']=='cylinder':
            return (p[:,0]**2+p[:,1]**2 <= (s['radius']+tolerance)**2)&(abs(p[:,2])<=s['height']/2+tolerance)
        if s['kind']=='box':
            return (abs(c*p[:,0]+a*p[:,1])<=s['size'][0]/2+tolerance)&(abs(-a*p[:,0]+c*p[:,1])<=s['size'][1]/2+tolerance)&(abs(p[:,2])<=s['size'][2]/2+tolerance)
        # Fixed wedge ramp, slope along local +X.
        x=c*p[:,0]+a*p[:,1];y=-a*p[:,0]+c*p[:,1];length,width,height=s['size']
        return (abs(x)<=length/2+tolerance)&(abs(y)<=width/2+tolerance)&(p[:,2]>=-tolerance)&(p[:,2]<=(x/length+.5)*height+tolerance)
    for s in removed:
        extent=np.array(s['size'])/2 if s['kind']=='box' else np.array([s['radius'],s['radius'],s['height']/2])
        points=xyz[tree.query_ball_point(s['loc'],float(np.linalg.norm(extent))+.01)]
        points=points[inside(points,s)&(points[:,2]>.025)]
        if len(points):
            retained_overlap=np.zeros(len(points),bool)
            for solid in kept:retained_overlap|=inside(points,solid)
            assert retained_overlap.all(),(s['name'],'leftover PCD points',points[~retained_overlap][:3])
    # Clean mapping world contains only retained collisions and the two door leaves.
    world=ET.parse(BASE/'scene/navigation_classic.world').getroot().find('world')
    main_link=world.find("model[@name='map_fire_scene']/link")
    assert len(main_link.findall('collision'))==67
    assert len(world.findall('model'))==3
    assert not any('F1_' in (uri.text or '') or 'F2_' in (uri.text or '') for uri in world.findall('.//uri'))
    source_checks=json.loads((BASE/'navigation_scene/source_checks.json').read_text())
    for name,digest in source_checks['sha256'].items():
        assert file_hash(BASE/'navigation_scene/navigation_lab_dynamic'/name)==digest,name
    model,manifest=load_bundle(BASE/'mts/bundle_factory_v3')
    assert model.map_id=='map_fire_factory_v3' and model.grid.revision==grid.revision
    assert model.pcd_hash==file_hash(BASE/'map.pcd')
    assert model.radius==.45 and model.uncertainty==.05
    assert len(model.semantic['regions'])==18 and not model.semantic['entities']
    np.testing.assert_array_equal(model.grid.data,grid.data)
    previous,_=load_bundle(ROOT/'tools/tests/fixtures/factory/bundle_factory_v2')
    assert model.grid.revision!=previous.grid.revision and model.pcd_hash!=previous.pcd_hash
    # Explicit synthetic observation contract on actual newly freed prior cells.
    # This does not stand in for the separately recorded live camera test.
    new_obstacle_checks=[]
    for name in ('Pallet_load','Loose_drum','Support_crate'):
        solid=next(s for s in removed if s['name']==name and model.grid.data[model.grid.cell(s['loc'][:2])]==0)
        live=OnlineSemantics(model)
        for second,nanosecond in [(50,0),(50,100000000)]:
            now=second+nanosecond*1e-9
            live.ingest(dict(source='rgbd_visual_observation',map_id=model.map_id,frame_id='map',status='ok',
                stamp=dict(sec=second,nanosec=nanosecond),entities=[dict(label='goods',
                    source='rgbd_visual_observation',pose={'position':solid['loc']},observed_at=now,ttl_s=1.)]),now)
        record=live.active(50.1)[0]
        assert not record['prior_geometry_present'] and record['risk']>0
        assert live.blocked_mask(50.1)[model.grid.cell(solid['loc'][:2])]
        assert live.active(51.2)[0]['persistence_policy']=='observed_free_space'
        new_obstacle_checks.append(name)
    rows,cols=np.indices(grid.data.shape)
    points=np.column_stack([grid.origin[0]+(cols.ravel()+.5)*grid.resolution,
                            grid.origin[1]+(rows.ravel()+.5)*grid.resolution])
    assignments=np.zeros(len(points),dtype=np.uint8)
    for region in model.semantic['regions']:assignments+=Polygon(region['polygon']).contains_points(points)
    assert (assignments[grid.data.ravel()==0]==1).all()
    routes={}
    for region in model.semantic['regions']:
        try:
            route=model.query(dict(operation='route',start=[-.8,-17.4],target=region['label']))
            routes[region['id']]=dict(reachable=True,length_m=route['length_m'])
        except ValueError as exc:routes[region['id']]=dict(reachable=False,reason=str(exc))
    assert sum(r['reachable'] for r in routes.values())==16
    for goal in ([0.,1.],[0.,8.8],[-12.5,-4.1]):model.query(dict(operation='route',start=[-.8,-17.4],goal=goal))
    report=dict(passed=True,retained_primitives=len(kept),removed_primitives=len(removed),
        additionally_freed_cells=freed,occupied_cells=int(mask.sum()),pcd_points=len(xyz),
        pcd_collision_entities_checked=len(coverage),pcd_max_probe_distance_m=max(r['max_probe_distance_m'] for r in coverage),
        removed_3d_volumes_checked=len(removed),full_navigation_scene_hashes_unchanged=True,
        complete_boundary_walls=True,semantic_regions=18,covered_free_cells=int((grid.data==0).sum()),
        synthetic_new_obstacle_checks=new_obstacle_checks,
        source_hashes={**sources,'pcd_sha256':model.pcd_hash},map_id=model.map_id,
        map_version=model.version,nodes=len(model.nodes),edges=len(model.graph['edges']),
        components=model.graph['components'],routes=routes,entity_coverage=coverage)
    (BASE/'coverage.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    (BASE/'mts/factory_v3_validation.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    out=ROOT/'artifacts/structural_prior_20261028';out.mkdir(parents=True,exist_ok=True)
    (out/'geometry_validation.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k not in ('routes','entity_coverage','source_hashes','map_version')},ensure_ascii=False,indent=2))

if __name__=='__main__':main()
