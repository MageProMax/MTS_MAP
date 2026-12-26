from pathlib import Path
import sys
import math
import numpy as np
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'rm_mts_map/test'))
from test_mts_map import fixture
from rm_task_agent.coverage import RegionSurvey
from rm_visual_perception.inspection import conservative_depth
from rm_task_agent.factory_patrol import FactoryPatrol
from nav_msgs.msg import OccupancyGrid
from types import SimpleNamespace
import time


def frame(stamp,depth=8.,translation=(1.,2.,.6)):
    return dict(source_session='test-camera',visibility_camera=dict(
        intrinsics=[[150.,0.,160.],[0.,150.,120.],[0.,0.,1.]],translation=list(translation),
        quaternion_xyzw=[-.5,.5,-.5,.5],width=320,height=240,observed_at=stamp),
        survey_depth=conservative_depth(np.full((240,320),depth)))


def test_plans_multiple_headings_without_claiming_coverage():
    model=fixture();survey=RegionSurvey(model,'left')
    route=survey.plan([1.,1.],{},10.)
    assert len(route)>1 and len({round(v['yaw'],3) for v in route})>1
    assert all(model.mask[model.grid.cell(v['point'])] for v in route)
    assert not survey.complete and not survey.covered.any()


def test_only_independent_valid_depth_frames_update_coverage():
    survey=RegionSurvey(fixture(),'left')
    count=len(survey.targets)
    survey.observe(frame(10.,.3));survey.observe(frame(10.2,np.nan))
    assert not survey.covered.any()
    survey.observe(frame(11.));assert not survey.covered.any()
    survey.observe(frame(11.));assert not survey.covered.any(),'duplicate frame counted twice'
    survey.observe(frame(11.2));assert survey.covered.any()
    assert not survey.complete,'one direction cannot complete a room'
    assert len(survey.targets)==count


def test_hazard_and_unreachable_space_never_shrink_denominator():
    model=fixture(disconnected=True);survey=RegionSurvey(model,'right');total=len(survey.targets)
    assert not survey.plan([1.,1.],{},10.)
    assert not survey.complete and survey.summary()['total_samples']==total and total>0
    model=fixture();survey=RegionSurvey(model,'left');total=len(survey.targets)
    hazard=dict(dynamic=True,risk=1.,label='fire_hazard',polygon=model.records['left']['polygon'])
    assert not survey.plan([5.,1.],{'regions':[hazard]},10.)
    assert len(survey.targets)==total and not survey.complete


def test_visited_or_failed_view_cannot_forge_coverage():
    survey=RegionSurvey(fixture(),'left');view=survey.views[0]
    survey.visited(view,0,True);survey.visited(view,0,False)
    assert not survey.covered.any() and not survey.complete
    assert view['id'] in survey.failed_views
    assert survey.audit()['observed_at']==[None]*len(survey.targets)


def test_empty_goal_across_a_live_costmap_barrier_is_not_reachable():
    grid=OccupancyGrid();grid.header.frame_id='map';grid.info.width=grid.info.height=6
    grid.info.resolution=1.;grid.info.origin.orientation.w=1.
    costs=np.zeros((6,6),dtype=int);costs[:,3]=100;grid.data=costs.ravel().tolist()
    fake=SimpleNamespace(navigation_grid=grid,navigation_grid_wall=time.monotonic(),navigation_components=None,
        pose=lambda:[1.5,1.5],costmap_cell=FactoryPatrol.costmap_cell)
    assert FactoryPatrol.navigation_clear(fake,[2.5,4.5])
    assert not FactoryPatrol.navigation_clear(fake,[4.5,4.5]),'empty cell on disconnected side was selected'
    costs[2,3]=0;grid.data=costs.ravel().tolist();fake.navigation_components=None
    assert FactoryPatrol.navigation_clear(fake,[4.5,4.5]),'measured reopening did not restore reachability'


def test_observed_foreground_reduces_nearby_view_predictions_without_coverage():
    survey=RegionSurvey(fixture(),'left');f=frame(10.,.3)
    survey.observe(f)
    evidence=list(survey.view_occlusion.values())
    assert evidence and any(np.isfinite(times).any() for times in evidence)
    assert not survey.covered.any()
    assert len(survey.targets)==survey.summary()['total_samples']


@pytest.mark.parametrize('yaw',[0.,math.pi/2,math.pi,3*math.pi/2])
def test_view_predictions_respect_both_inspection_heights_and_camera_frustum(yaw):
    survey=RegionSurvey(fixture(),'left')
    point=survey.targets[np.argmin(np.linalg.norm(survey.targets[:,:2]-[2.,2.],axis=1)),:2]
    view=dict(id='near-high-target',point=(point-.65*np.array([math.cos(yaw),math.sin(yaw)])).tolist(),yaw=yaw)
    indices=np.flatnonzero(np.all(survey.targets[:,:2]==point,axis=1))
    assert survey._visible(view)[indices].all(),'horizontal prediction should reproduce the old false gain'
    f=frame(10.,.3,translation=(*view['point'],.45))
    c,s=math.cos(yaw/2),math.sin(yaw/2)
    f['visibility_camera']['quaternion_xyzw']=[-.5*(c+s),.5*(c-s),.5*(s-c),.5*(c+s)]
    survey.observe(f)
    visible=survey._visible(view)
    assert visible[indices[0]],'the low inspection height is inside the image'
    assert not visible[indices[1]],'the high inspection height is above the image'
    assert not survey.covered.any(),'camera geometry only guides planning'


def test_view_prediction_cache_refreshes_when_camera_calibration_changes():
    survey=RegionSurvey(fixture(),'left')
    point=survey.targets[np.argmin(np.linalg.norm(survey.targets[:,:2]-[2.,2.],axis=1)),:2]
    view=dict(id='calibration-change',point=(point-[.65,0.]).tolist(),yaw=0.)
    indices=np.flatnonzero(np.all(survey.targets[:,:2]==point,axis=1))
    survey.observe(frame(10.,.3,translation=(*view['point'],.45)))
    assert not survey._visible(view)[indices[1]]
    survey.observe(frame(10.2,.3,translation=(*view['point'],.8)))
    assert survey._visible(view)[indices[1]],'old camera height must not leave a stale visibility mask'


def test_view_predictions_preserve_measured_camera_mounting_tilt():
    survey=RegionSurvey(fixture(),'left')
    point=survey.targets[np.argmin(np.linalg.norm(survey.targets[:,:2]-[2.,2.],axis=1)),:2]
    view=dict(id='tilted-camera',point=(point-[.65,0.]).tolist(),yaw=0.)
    indices=np.flatnonzero(np.all(survey.targets[:,:2]==point,axis=1))
    f=frame(10.,.3,translation=(*view['point'],.45))
    c,s=math.cos(-.6/2),math.sin(-.6/2)
    f['visibility_camera']['quaternion_xyzw']=[-.5*(c+s),.5*(c+s),.5*(s-c),.5*(c-s)]
    survey.observe(f);visible=survey._visible(view)
    assert visible[indices[1]],'upward mounting tilt brings the high target into view'
    assert not visible[indices[0]],'a low target outside the tilted image cannot provide predicted gain'
    assert not survey.covered.any()


def test_temporary_blockage_defers_all_headings_at_position_then_allows_retry():
    survey=RegionSurvey(fixture(),'left');survey.views=survey.views[:2];view=survey.views[0]
    survey.visited(view,0,False,'person obstructed approach');survey.defer_position(view,20.)
    assert not survey.plan([1.,1.],{},10.)
    assert survey.plan([1.,1.],{},21.),'a cleared temporary obstruction must not permanently erase the view'
    assert not survey.covered.any()


def test_live_reachability_is_checked_once_per_position_and_refreshed_each_plan():
    survey=RegionSurvey(fixture(),'left');calls=[];clear=[True]
    def navigation_clear(point):
        calls.append(tuple(point));return clear[0]
    assert survey.plan([1.,1.],{},10.,navigation_clear)
    assert calls and len(calls)==len(set(calls)),'eight headings must share one position check'
    clear[0]=False;calls.clear()
    assert not survey.plan([1.,1.],{},11.,navigation_clear),'a newly blocked position must be rechecked'
    assert calls and len(calls)==len(set(calls))


def test_low_yield_view_prioritizes_other_sides_without_erasing_retry_candidates():
    survey=RegionSurvey(fixture(),'left')
    first=survey.views[0]
    neighbor=next(v for v in survey.views if v['yaw']==0. and 0.<math.dist(first['point'],v['point'])<1.5)
    opposite=next(v for v in survey.views if v['point']==neighbor['point'] and v['yaw']==math.pi)
    survey.views=[neighbor,opposite]
    survey._visible=lambda _:np.ones(len(survey.targets),dtype=bool)
    assert survey.plan(neighbor['point'],{},10.)[0]['id']==neighbor['id']
    survey.visited(dict(first,expected_unobserved_samples=20),0,True)
    route=survey.plan(neighbor['point'],{},100.)
    assert route[0]['id']==opposite['id'],'a neighboring candidate ID must not repeat the same unproductive side'
    survey.views=[neighbor]
    assert survey.plan(neighbor['point'],{},101.),'poor gain cannot remove the remaining views'
    assert not survey.covered.any() and survey.summary()['total_samples']==len(survey.targets)


def test_foreground_discount_follows_sightline_and_expires_without_removing_views():
    survey=RegionSurvey(fixture(),'left')
    front,side=survey.views[3*8],survey.views[9*8]
    survey.views=[front,side]
    target=np.argmin(np.linalg.norm(survey.targets-[2.75,1.75,.25],axis=1))
    mask=np.arange(len(survey.targets))==target
    survey._visible=lambda _:mask
    start=front['point']
    assert survey.plan(start,{},9.)[0]['id']==front['id']
    # Observe from farther back than the candidate, outside the 1 m near-view gate.
    survey.observe(frame(10.,2.,(-.65,1.55,.6)))
    assert survey.plan(start,{},11.)[0]['id']==side['id']
    survey.views=[front]
    assert survey.plan(start,{},11.),'a predicted obstruction cannot exclude the last viewpoint'
    survey.views=[front,side]
    assert survey.plan(start,{},101.)[0]['id']==front['id']
    assert survey.hits[target]==0 and not survey.covered.any()
    survey.observe(frame(102.,2.,(-.65,1.55,.6)))
    survey.observe(frame(103.,8.,(-.65,1.55,.6)))
    assert survey.plan(start,{},104.)[0]['id']==front['id']
    assert survey.hits[target]==1 and not survey.covered[target]


def test_unrelated_or_invalid_depth_does_not_renew_old_occlusion():
    survey=RegionSurvey(fixture(),'left')
    view=survey.views[3*8]
    survey.views=[view]
    survey.observe(frame(10.,.3,(*view['point'],.6)))
    blocked=np.isfinite(survey.view_occlusion[view['id']])
    assert blocked.any()
    survey._visible=lambda _:blocked
    assert not survey.plan(view['point'],{},11.)
    survey.observe(frame(24.,np.nan,(*view['point'],.6)))
    assert survey.plan(view['point'],{},26.)
    assert not survey.hits.any()


def test_camera_between_obstacle_and_target_is_not_discounted():
    survey=RegionSurvey(fixture(),'left')
    survey.observe(frame(10.,1.,(-.65,1.55,.6)))
    target=np.argmin(np.linalg.norm(survey.targets-[2.75,1.75,.25],axis=1))
    # The measured foreground is at x=.35, behind the camera at x=1.55.
    candidate=survey.position_indices[(1.55,1.55)]
    assert survey.occluded[target]
    assert not np.isfinite(survey.blocked_at[candidate,target])
