import numpy as np
import pytest
from rm_visual_perception.inspection import conservative_depth,observed_samples,project_samples


def camera():
    return dict(intrinsics=[[100.,0.,160.],[0.,100.,120.],[0.,0.,1.]],translation=[0.,0.,0.],
        quaternion_xyzw=[0.,0.,0.,1.],width=320,height=240,observed_at=10.)


def test_foreground_invalid_and_offscreen_never_become_observed():
    points=np.array([[0.,0.,2.],[.2,0.,2.],[10.,0.,2.],[0.,0.,-1.]])
    depth=np.full((240,320),4.)
    assert observed_samples(points,camera(),conservative_depth(depth)).tolist()==[True,True,False,False]
    assert not observed_samples(points,camera(),conservative_depth(np.full((240,320),1.))).any()
    depth[120,160]=np.nan
    assert not observed_samples(points[:1],camera(),conservative_depth(depth)).any()
    depth[120,160]=.5
    assert not observed_samples(points[:1],camera(),conservative_depth(depth)).any()


def test_depth_uses_whole_block_minimum_and_does_not_round_up():
    depth=np.full((240,320),3.9999);depth[120,160]=1.2349
    valid,measured,expected=project_samples([[0.,0.,2.]],camera(),conservative_depth(depth))
    assert valid[0] and measured[0]==1.234 and expected[0]==2.


def test_wrong_calibration_dimensions_and_nonunit_rotation_rejected():
    depth=conservative_depth(np.full((240,320),4.));c=camera();c['width']=640
    with pytest.raises(ValueError):observed_samples([[0.,0.,2.]],c,depth)
    c=camera();c['quaternion_xyzw']=[0.,0.,0.,2.]
    with pytest.raises(ValueError):observed_samples([[0.,0.,2.]],c,depth)
