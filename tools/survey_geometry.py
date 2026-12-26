"""Survey planning from SDF geometry, only for an isolated simulation rescan.

This geometry plans survey motion; it NEVER marks the resulting map as observed.
The navigation map is built from actual saved LiDAR rays by observed_map.py.
"""
import heapq
from collections import deque
import math
import xml.etree.ElementTree as ET
import numpy as np


def pose(text):
    values=list(map(float,(text or '0 0 0 0 0 0').split()))
    if len(values)!=6 or not np.isfinite(values).all() or max(abs(values[3]),abs(values[4]))>.01:
        raise ValueError('unsupported nonplanar SDF survey pose')
    return values


def compose(a,b):
    c,s=math.cos(a[5]),math.sin(a[5])
    return [a[0]+c*b[0]-s*b[1],a[1]+s*b[0]+c*b[1],a[2]+b[2],0.,0.,a[5]+b[5]]


class SurveyGrid:
    def __init__(self,world,resolution=.1,clearance=.65):
        self.resolution=resolution;self.origin=np.array([-12.,-8.])
        self.shape=(150,230)
        yy,xx=np.indices(self.shape);x=self.origin[0]+(xx+.5)*resolution;y=self.origin[1]+(yy+.5)*resolution
        # Inner bounds of this fixed custom_room; outside is never traversed.
        occupied=(x<-9.65)|(x>7.75)|(y<-5.76)|(y>3.87)
        world=ET.parse(world).getroot().find('world')
        for model in world.findall('model'):
            if model.get('name') in ('ground_plane','sun'):continue
            for link in model.findall('link'):
                for collision in link.findall('collision'):
                    center=compose(compose(pose(model.findtext('pose')),pose(link.findtext('pose'))),pose(collision.findtext('pose')))
                    box=collision.findtext('geometry/box/size');radius=collision.findtext('geometry/cylinder/radius')
                    if box:
                        sx,sy,sz=map(float,box.split())
                        if center[2]+sz/2<.05 or center[2]-sz/2>.85:continue
                        c,s=math.cos(center[5]),math.sin(center[5]);dx=x-center[0];dy=y-center[1]
                        # Exact distance to an oriented collision box + half-cell diagonal.
                        ax=np.maximum(np.abs(c*dx+s*dy)-sx/2,0);ay=np.maximum(np.abs(-s*dx+c*dy)-sy/2,0)
                        occupied |= np.hypot(ax,ay)<=clearance+resolution/math.sqrt(2)
                    elif radius:
                        occupied |= np.hypot(x-center[0],y-center[1])<=float(radius)+clearance+resolution/math.sqrt(2)
        self.free=~occupied

    def cell(self,point):
        x,y=np.floor((np.asarray(point)-self.origin)/self.resolution).astype(int)
        return int(y),int(x)

    def xy(self,cell):
        y,x=cell;return tuple(self.origin+np.array([x+.5,y+.5])*self.resolution)

    def safe(self,point):
        y,x=self.cell(point)
        return 0<=y<self.shape[0] and 0<=x<self.shape[1] and bool(self.free[y,x])

    def path(self,start,goal):
        start,goal=self.cell(start),self.cell(goal)
        if not self.safe(self.xy(start)) or not self.safe(self.xy(goal)):return []
        queue=[(0,0,start)];cost={start:0};parent={}
        while queue:
            _,g,cell=heapq.heappop(queue)
            if g!=cost.get(cell):continue
            if cell==goal:
                result=[cell]
                while cell!=start:cell=parent[cell];result.append(cell)
                return [self.xy(c) for c in reversed(result)]
            for dy,dx in ((1,0),(-1,0),(0,1),(0,-1)):
                nxt=(cell[0]+dy,cell[1]+dx)
                if not (0<=nxt[0]<self.shape[0] and 0<=nxt[1]<self.shape[1] and self.free[nxt]):continue
                if g+1>=cost.get(nxt,float('inf')):continue
                cost[nxt]=g+1;parent[nxt]=cell
                h=abs(nxt[0]-goal[0])+abs(nxt[1]-goal[1]);heapq.heappush(queue,(g+1+h,g+1,nxt))
        return []

    def route(self,start):
        if not self.safe(start):raise ValueError('survey start is obstructed')
        queue=deque([self.cell(start)]);seen={self.cell(start)}
        while queue:
            y,x=queue.popleft()
            for dy,dx in ((1,0),(-1,0),(0,1),(0,-1)):
                cell=(y+dy,x+dx)
                if cell in seen or not (0<=cell[0]<self.shape[0] and 0<=cell[1]<self.shape[1] and self.free[cell]):continue
                seen.add(cell);queue.append(cell)
        points=np.asarray([self.xy(cell) for cell in sorted(seen)])
        distances=np.linalg.norm(points-start,axis=1);targets=[]
        while distances.max()>2.1:
            target=tuple(points[distances.argmax()]);targets.append(target)
            distances=np.minimum(distances,np.linalg.norm(points-target,axis=1))
        selected=list(targets)
        route=[];current=start
        while targets:
            target=min(targets,key=lambda p:math.dist(p,current));targets.remove(target)
            raw=self.path(current,target)
            # Keep all bends and straight-run points at <=0.8 m intervals.
            for i,p in enumerate(raw[1:],1):
                turn=i<len(raw)-1 and not np.allclose(np.asarray(raw[i])-raw[i-1],np.asarray(raw[i+1])-raw[i])
                if i%8==0 or turn or i==len(raw)-1:route.append(p)
            current=target
        raw=self.path(current,start)
        route.extend(raw[i] for i in range(1,len(raw)) if i%8==0 or i==len(raw)-1 or
            (i<len(raw)-1 and not np.allclose(np.asarray(raw[i])-raw[i-1],np.asarray(raw[i+1])-raw[i])))
        return selected,route
