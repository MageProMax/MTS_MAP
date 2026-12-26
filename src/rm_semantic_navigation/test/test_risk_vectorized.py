import math
import numpy as np
from rm_semantic_navigation.risk import rasterize
from rm_semantic_navigation.grounding import interior_margin


def test_vectorized_costs_match_scalar_geometry_with_rotation_and_overlaps():
    polygon=[[-1.,-1.],[2.,-1.],[2.,1.],[.5,1.],[.5,2.],[-1.,2.]]
    rows=[dict(kind='region',alignment={'valid':True},fact=dict(risk=.4,polygon=polygon)),
          dict(kind='entity',alignment={'valid':True},fact=dict(risk=1.,radius=.35,pose={'position':[1.,1.,0.]}))]
    width,height,resolution=67,49,.1;origin=(-2.,-2.);padding=.27
    for yaw in (0.,.37,math.pi/2):
        expected=[];c,s=math.cos(yaw),math.sin(yaw);pad=padding+resolution/math.sqrt(2)
        for row in range(height):
            for col in range(width):
                gx,gy=(col+.5)*resolution,(row+.5)*resolution
                x,y=origin[0]+c*gx-s*gy,origin[1]+s*gx+c*gy
                value=round(.4*98) if interior_margin(x,y,polygon)>=-pad else 0
                if math.hypot(x-1.,y-1.)<=pad+.35:value=100
                expected.append(value)
        np.testing.assert_array_equal(rasterize(rows,width,height,resolution,origin,yaw,padding),expected)
