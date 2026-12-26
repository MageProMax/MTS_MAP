"""Independent XY collision geometry from the test world's SDF (test use only)."""
import math
import xml.etree.ElementTree as ET
import numpy as np

def transform(element):
    p=[float(x) for x in (element.findtext('pose') or '0 0 0 0 0 0').split()]
    assert abs(p[3])+abs(p[4])<1e-4,'Test supports planar static geometry'
    c,s=math.cos(p[5]),math.sin(p[5])
    return np.array([[c,-s,p[0]],[s,c,p[1]],[0,0,1.]])

def load_world(path):
    shapes=[]
    for model in ET.parse(path).getroot().find('world').findall('model'):
        for link in model.findall('link'):
            for collision in link.findall('collision'):
                g=collision.find('geometry');tf=transform(model)@transform(link)@transform(collision)
                if g.find('box') is not None:
                    size=np.fromstring(g.findtext('box/size'),sep=' ')
                    shapes.append(('box',np.linalg.inv(tf),size[:2]/2))
                elif g.find('cylinder') is not None:shapes.append(('circle',np.linalg.inv(tf),float(g.findtext('cylinder/radius'))))
    assert shapes
    return shapes

def distance_to_world(x,y,shapes):
    x=np.asarray(x);y=np.asarray(y);p=np.stack((x.ravel(),y.ravel(),np.ones(x.size)))
    result=np.full(x.size,np.inf)
    for kind,inv,size in shapes:
        local=(inv@p)[:2].T
        if kind=='box':d=np.linalg.norm(np.maximum(np.abs(local)-size,0),axis=1)
        else:d=np.maximum(np.linalg.norm(local,axis=1)-size,0)
        result=np.minimum(result,d)
    return result.reshape(x.shape)
