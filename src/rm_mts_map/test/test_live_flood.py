"""Single-source acceleration must preserve exact four-connected reachability."""
from collections import deque
import numpy as np
import pytest
from rm_mts_map.topology import flood,trace


@pytest.mark.parametrize('seed',range(8))
def test_compiled_flood_matches_independent_breadth_first_oracle(seed):
    rng=np.random.default_rng(seed);mask=rng.random((37,53))>.28;start=(18,26);mask[start]=True
    expected=np.full(mask.shape,np.inf);expected[start]=0.;queue=deque([start])
    while queue:
        r,c=queue.popleft()
        for dr,dc in ((-1,0),(0,-1),(0,1),(1,0)):
            nr,nc=r+dr,c+dc
            if 0<=nr<37 and 0<=nc<53 and mask[nr,nc] and not np.isfinite(expected[nr,nc]):
                expected[nr,nc]=expected[r,c]+1;queue.append((nr,nc))
    owner,distance,parent=flood(mask,[start]);np.testing.assert_array_equal(distance,expected)
    np.testing.assert_array_equal(owner>=0,np.isfinite(expected))
    for cell in [tuple(p) for p in np.argwhere(np.isfinite(expected))[::13]]:
        path=trace(cell,parent);assert path[-1]==start and len(path)-1==expected[cell]
        assert all(mask[p] for p in path)
        assert all(abs(a[0]-b[0])+abs(a[1]-b[1])==1 for a,b in zip(path,path[1:]))


def test_compiled_flood_never_bridges_a_diagonal_or_closed_wall():
    mask=np.ones((30,40),bool);mask[:,20]=False;mask[0,0]=False
    _,distance,parent=flood(mask,[(15,10)])
    assert not np.isfinite(distance[:,21:]).any()
    assert not np.isfinite(distance[0,0])
    assert (parent[:,21:]==-1).all()
