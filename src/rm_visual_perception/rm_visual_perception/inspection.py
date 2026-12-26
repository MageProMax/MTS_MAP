"""Conservative registered RGB-D evidence shared by surveys and portal checks.

Unknown/invalid pixels stay unknown. Planning predictions never enter here.
"""
import math
import numpy as np


def conservative_depth(depth, stride=6):
    depth=np.asarray(depth,dtype=float)
    if depth.ndim!=2 or not 1<=stride<=16:raise ValueError('invalid survey depth image')
    h,w=depth.shape;rows=math.ceil(h/stride);cols=math.ceil(w/stride)
    padded=np.full((rows*stride,cols*stride),np.nan)
    padded[:h,:w]=depth
    blocks=padded.reshape(rows,stride,cols,stride).transpose(0,2,1,3)
    good=np.all(np.isfinite(blocks)&(blocks>=.15)&(blocks<=10.),axis=(2,3))
    values=np.min(np.where(np.isfinite(blocks),blocks,np.inf),axis=(2,3))
    # Round down: compression must never invent additional free range.
    values=np.floor(values*1000.)/1000.
    return dict(width=w,height=h,stride=stride,rows=rows,cols=cols,
                ranges_m=[float(v) if ok else None for v,ok in zip(values.ravel(),good.ravel())])


def rotation_matrix(quaternion):
    q=np.asarray(quaternion,dtype=float)
    if q.shape!=(4,) or not np.isfinite(q).all() or abs(np.linalg.norm(q)-1.)>.001:
        raise ValueError('invalid camera rotation')
    x,y,z,w=q
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])


def project_samples(points,camera,evidence,max_range=6.,return_frustum=False):
    """Return validity, measured conservative depth and target optical depth.

    A valid pixel is not automatically a visible target: callers must compare
    measured and expected depth to reject foreground occluders.
    """
    points=np.asarray(points,dtype=float)
    k=np.asarray(camera['intrinsics'],dtype=float)
    translation=np.asarray(camera['translation'],dtype=float)
    w,h=int(camera['width']),int(camera['height'])
    stride=int(evidence['stride']);rows=int(evidence['rows']);cols=int(evidence['cols'])
    if (points.ndim!=2 or points.shape[1]!=3 or not np.isfinite(points).all()
        or k.shape!=(3,3) or not np.isfinite(k).all() or k[0,0]<=0 or k[1,1]<=0
        or translation.shape!=(3,) or not np.isfinite(translation).all()
        or w<=0 or h<=0 or w>1280 or h>960 or not 1<=stride<=16
        or evidence['width']!=w or evidence['height']!=h
        or rows!=math.ceil(h/stride) or cols!=math.ceil(w/stride)
        or len(evidence['ranges_m'])!=rows*cols):
        raise ValueError('camera/depth evidence mismatch')
    depth=np.asarray(evidence['ranges_m'],dtype=float).reshape(rows,cols)
    optical=(points-translation)@rotation_matrix(camera['quaternion_xyzw'])
    z=optical[:,2]
    safe_z=np.where(z>.001,z,1.)
    u=k[0,0]*optical[:,0]/safe_z+k[0,2]
    v=k[1,1]*optical[:,1]/safe_z+k[1,2]
    good=(z>=.2)&(z<=max_range)&(u>=2)&(u<w-2)&(v>=2)&(v<h-2)
    rr=np.clip(np.floor(v/stride),0,rows-1).astype(int)
    cc=np.clip(np.floor(u/stride),0,cols-1).astype(int)
    measured=depth[rr,cc]
    frustum=good.copy()
    good &= np.isfinite(measured)&(measured>=.15)&(measured<=10.)
    if return_frustum:return good,measured,z,frustum
    return good,measured,z


def observed_samples(points,camera,evidence,max_range=6.,tolerance=.03):
    valid,measured,expected=project_samples(points,camera,evidence,max_range)
    return valid&(measured>=expected-tolerance)
