import numpy as np
from rm_visual_perception.surface_evidence import sample_surfaces


def test_tilted_board_samples_exclude_distant_background_cluster():
    depth=np.full((100,100),3.,dtype=np.float32)
    depth[:,53:]=6.
    k=np.array([[100.,0.,50.],[0.,100.,50.],[0.,0.,1.]])
    # Most of the central box lies on a surface at 3 m; its right edge is wall.
    samples=sample_surfaces(depth,[20,20,60,60],k,[0.,0.,0.],[0.,0.,0.,1.])
    assert len(samples)>=6
    assert all(p[2]==3. for p in samples)


def test_invalid_depth_does_not_invent_occupied_evidence():
    depth=np.full((100,100),np.nan,dtype=np.float32)
    assert sample_surfaces(depth,[20,20,60,60],np.eye(3),[0.,0.,0.],[0.,0.,0.,1.])==[]
