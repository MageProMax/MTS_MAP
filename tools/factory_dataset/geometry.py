"""Offline simulator annotations. This module is NEVER imported by perception.

Labels come from authored scene geometry and actual rendered depth, independently
of the detector. Pallet loads and carton/board piles are annotated as grouped
physical instances. These are in-domain simulation labels, not real-world GT.
"""
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation

CLASSES=('fire','person','goods','drum','pallet','board')


def pose(text):
    values=np.fromstring(text or '0 0 0 0 0 0',sep=' ')
    return values[:3],Rotation.from_euler('xyz',values[3:]).as_matrix()


def shape(kind,center,size,rotation=None):
    return dict(kind=kind,center=np.asarray(center,float),size=np.asarray(size,float),
                rotation=np.eye(3) if rotation is None else np.asarray(rotation,float))


def box(spec):
    return shape('box',spec['loc'],spec['size'],Rotation.from_euler('z',spec.get('yaw',0)).as_matrix())


class SceneLabels:
    def __init__(self,folder):
        self.folder=Path(folder)
        self.source=json.loads((self.folder/'scenarios.json').read_text())
        self.groups=[];self.people={}
        objects=self.source['obstacles'];last_carton=None;last_pallet=None;last_boards=None
        for index,s in enumerate(objects):
            name=s['name'];group=None
            if name.startswith('Loose_box_'):
                group=self.add(name,'goods',[box(s)]);last_carton=group
            elif name=='Offset_stacked_carton':
                if last_carton is None:raise ValueError('stack without carton base')
                last_carton['shapes'].append(box(s))
            elif name.startswith('Freight_') or name=='Support_crate':
                self.add(f'{name}_{index}','goods',[box(s)])
            elif name in ('Drum','Loose_drum'):
                pieces=[shape('cylinder',s['loc'],[s['radius'],s['height']])]
                for z in ([.1,.84] if name=='Drum' else [.08,s['height']-.08]):
                    pieces.append(shape('cylinder',[*s['loc'][:2],z],
                        [s['radius']+(.01 if name=='Drum' else .014),.05 if name=='Drum' else .04]))
                self.add(f'{name}_{index}','drum',pieces)
            elif name=='Pallet_base':
                last_pallet=self.add(f'pallet_{index}','pallet',[box(s)])
                yaw=s.get('yaw',0);c,a=math.cos(yaw),math.sin(yaw)
                for dy in np.linspace(-.34,.34,5):
                    last_pallet['shapes'].append(shape('box',[s['loc'][0]-dy*a,s['loc'][1]+dy*c,.20],
                        [1.12,.12,.045],Rotation.from_euler('z',yaw).as_matrix()))
            elif name=='Pallet_load':
                last_pallet['shapes'].append(box(s))
                last_pallet['shapes'].append(shape('box',[*s['loc'][:2],s['loc'][2]+s['size'][2]/2+.01],
                    [.05,.65,.015],Rotation.from_euler('z',s['yaw']).as_matrix()))
            elif name=='Dropped_board':
                if last_boards is None or np.linalg.norm(last_boards['shapes'][0]['center'][:2]-s['loc'][:2])>.4:
                    last_boards=self.add(f'board_pile_{index}','board',[])
                last_boards['shapes'].append(box(s))
            elif name=='Leaning_panel_collision':
                self.add(f'leaning_board_{index}','board',[shape('box',s['loc'],[.55,.09,1.4],
                    Rotation.from_euler('xyz',[0,.58,s['yaw']]).as_matrix())])
        root=ET.parse(self.folder/'navigation_classic.world').getroot()
        main=root.find("world/model[@name='navigation_lab_dynamic']/link")
        fires={}
        for visual in main.findall('visual'):
            geometry=visual.find('geometry');t,r=pose(visual.findtext('pose'))
            if geometry.find('box') is not None:
                size=np.fromstring(geometry.findtext('box/size'),sep=' ')
                if np.allclose(size[:2],[1.08,1.08],atol=1e-7) and min(abs(t[0]-v) for v in (-15.7,-10.8,-5.9))<1e-6:
                    self.add('stored_'+visual.get('name'),'goods',[shape('box',t,size,r)])
            uri=geometry.findtext('mesh/uri','')
            if '_Flame_' in uri or '_Core_' in uri:
                name=Path(uri).name;key=name.split('_')[0]
                mesh=ET.parse(self.folder/name).getroot()
                raw=mesh.find('.//{*}float_array')
                vertices=np.fromstring(raw.text,sep=' ').reshape(-1,3)@r.T+t
                center=(vertices.min(axis=0)+vertices.max(axis=0))/2
                solid=shape('mesh_volume',center,vertices.max(axis=0)-vertices.min(axis=0))
                if key not in fires:fires[key]=self.add(key,'fire',[])
                fires[key]['shapes'].append(solid)
        for model in root.findall('world/model'):
            if not model.get('name','').startswith('person_'):continue
            mt,mr=pose(model.findtext('pose'));pieces=[]
            for visual in model.findall('link/visual'):
                t,r=pose(visual.findtext('pose'));g=visual.find('geometry')
                if g.find('box') is not None:kind='box';size=np.fromstring(g.findtext('box/size'),sep=' ')
                elif g.find('cylinder') is not None:kind='cylinder';size=[float(g.findtext('cylinder/radius')),float(g.findtext('cylinder/length'))]
                elif g.find('sphere') is not None:kind='sphere';size=[float(g.findtext('sphere/radius'))]
                else:raise ValueError('unsupported person visual geometry')
                pieces.append(shape(kind,t,size,r))
            group=self.add(model.get('name'),'person',[])
            self.people[model.get('name')]=(group,pieces)
            self.set_person_pose(model.get('name'),mt,mr)

    def add(self,key,label,shapes):
        group=dict(id=key,label=label,shapes=shapes,instance_id=len(self.groups)+1)
        self.groups.append(group);return group

    def set_person_pose(self,name,t,r):
        group,local=self.people[name]
        group['shapes']=[shape(s['kind'],s['center']@r.T+t,s['size'],r@s['rotation']) for s in local]

    @staticmethod
    def extent(s):
        if s['kind']=='cylinder':return np.array([s['size'][0],s['size'][0],s['size'][1]/2])
        if s['kind']=='sphere':return np.repeat(s['size'][0],3)
        return s['size']/2

    def bounds(self,group):
        minima=[];maxima=[]
        for s in group['shapes']:
            extent=np.abs(s['rotation'])@self.extent(s)
            minima.append(s['center']-extent);maxima.append(s['center']+extent)
        return np.min(minima,axis=0),np.max(maxima,axis=0)

    def annotate(self,depth,k,camera_t,optical_r):
        h,w=depth.shape;v,u=np.indices((h,w))
        finite_depth=np.where(np.isfinite(depth),depth,0.)
        optical=np.stack([(u-k[0,2])*finite_depth/k[0,0],(v-k[1,2])*finite_depth/k[1,1],finite_depth],axis=-1)
        world=optical@optical_r.T+camera_t
        instance=np.zeros((h,w),np.uint16);errors=np.full((h,w),np.inf,np.float32)
        for group in self.groups:
            low,high=self.bounds(group)
            center=(low+high)/2
            if np.linalg.norm(center-camera_t)>11+np.linalg.norm(high-low)/2:continue
            corners=np.array([[x,y,z] for x in (low[0],high[0]) for y in (low[1],high[1]) for z in (low[2],high[2])])
            corners=(corners-camera_t)@optical_r
            if (corners[:,2]<=.05).all():continue
            if (corners[:,2]>.05).all():
                pu=k[0,0]*corners[:,0]/corners[:,2]+k[0,2];pv=k[1,1]*corners[:,1]/corners[:,2]+k[1,2]
                x0,x1=max(0,int(pu.min())-3),min(w,int(pu.max())+4)
                y0,y1=max(0,int(pv.min())-3),min(h,int(pv.max())+4)
                if x1<=x0 or y1<=y0:continue
            else:x0,x1,y0,y1=0,w,0,h
            points=world[y0:y1,x0:x1];valid=np.isfinite(points).all(axis=-1)&(depth[y0:y1,x0:x1]>=.15)&(depth[y0:y1,x0:x1]<9.5)
            for s in group['shapes']:
                local=(points-s['center'])@s['rotation']
                if s['kind']=='cylinder':signed=np.maximum(np.linalg.norm(local[:,:,:2],axis=-1)-s['size'][0],np.abs(local[:,:,2])-s['size'][1]/2)
                elif s['kind']=='sphere':signed=np.linalg.norm(local,axis=-1)-s['size'][0]
                else:signed=np.max(np.abs(local)-s['size']/2,axis=-1)
                error=np.abs(signed)
                occupied=valid&(signed<=.025)&(signed>=-.025)
                if s['kind']=='mesh_volume':occupied=valid&(signed<=.012);error=np.where(occupied,.03,np.inf)
                region=errors[y0:y1,x0:x1];better=occupied&(error<region)
                region[better]=error[better];instance[y0:y1,x0:x1][better]=group['instance_id']
        annotations=[]
        for group in self.groups:
            rows,cols=np.where(instance==group['instance_id'])
            if len(rows)<24:continue
            x,y=int(cols.min()),int(rows.min());bw,bh=int(cols.max()-x+1),int(rows.max()-y+1)
            if min(bw,bh)<4:continue
            annotations.append(dict(label=group['label'],bbox_xywh=[x,y,bw,bh],
                geometry_id=group['id'],instance_id=group['instance_id'],visible_pixels=len(rows),
                annotation_source='authored_geometry_and_rendered_depth_not_detector_output'))
        return annotations,instance
