"""Destination ranking must respect both walls and current incident clearance."""
from pathlib import Path
import sys
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'rm_mts_map/test'))
from test_mts_map import fixture
from rm_task_agent.factory_policy import candidates,reachable_distances,reorder


def test_disconnected_room_never_becomes_a_candidate():
    model=fixture(disconnected=True)
    assert candidates(model,'left',{},10.,[1.,1.])
    assert candidates(model,'right',{},10.,[1.,1.])==[]


def test_current_hazard_closes_a_door_and_cache_updates_when_cleared():
    model=fixture();scene={'regions':[dict(label='fire_hazard',dynamic=True,risk=1.,region_ids=['right'],
        polygon=[[3.3,1.2],[3.7,1.2],[3.7,2.8],[3.3,2.8]])]}
    assert candidates(model,'right',{},10.,[1.,1.])
    assert candidates(model,'right',scene,10.,[1.,1.])==[]
    assert reorder(model,['right','left'],scene,[1.,1.],10.)==['left','right']
    assert candidates(model,'right',{},10.,[1.,1.])


def test_retained_cargo_blocks_door_but_expired_person_does_not():
    model=fixture();record=dict(id='cargo',label='pallet',risk=.7,radius=.8,observed_at=1.,
        persistence_policy='observed_free_space',pose={'position':[3.5,2.,.4]})
    assert candidates(model,'right',{'entities':[record]},10.,[1.,1.])==[]
    record.update(label='person',persistence_policy='transient')
    assert candidates(model,'right',{'entities':[record]},10.,[1.,1.])


def test_geodesic_distance_uses_door_detour():
    model=fixture();start=[1.,.8];goal=[6.,.8]
    distances=reachable_distances(model,start,{},10.)
    assert np.isfinite(distances[model.grid.cell(goal)])
    assert distances[model.grid.cell(goal)]>5.5
