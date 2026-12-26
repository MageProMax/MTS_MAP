import copy
import numpy as np
from test_mts_map import fixture
from rm_mts_map.portal_observation import PortalObservations
from rm_visual_perception.inspection import conservative_depth


def frame(t,depth=6.,entities=()):
    return dict(source_session='camera-one',visibility_camera=dict(
        intrinsics=[[150.,0.,160.],[0.,150.,120.],[0.,0.,1.]],translation=[0.,2.,.8],
        quaternion_xyzw=[-.5,.5,-.5,.5],width=320,height=240,observed_at=t),
        survey_depth=conservative_depth(np.full((240,320),depth)),entities=list(entities))


def feed(monitor,depth,entities=(),start=10.):
    for t in (start,start+.2,start+.4):monitor.ingest(frame(t,depth,entities),t)


def test_confirmed_closed_door_blocks_route_and_positive_clear_views_reopen():
    model=fixture();version=copy.deepcopy(model.version);monitor=PortalObservations(model)
    monitor.ingest(frame(10.,3.5),10.)
    assert not monitor.blocked_mask(10.).any(),'one frame cannot close a doorway'
    feed(monitor,3.5,start=11.)
    assert monitor.active(11.4)[0]['state']=='door_closed'
    assert monitor.blocked_mask(11.4).any()
    try:model.query(dict(operation='route',start=[1.,2.],goal=[6.,2.]),monitor.blocked_mask(11.4))
    except ValueError:pass
    else:raise AssertionError('closed entrance did not remove connectivity')
    feed(monitor,np.nan,start=13.);feed(monitor,1.,start=14.)
    assert monitor.active(14.4)[0]['blocked'],'invalid depth or foreground occlusion cleared a door'
    feed(monitor,6.,start=15.)
    assert monitor.active(15.4)[0]['state']=='open' and not monitor.blocked_mask(15.4).any()
    assert model.version==version,'online doorway state rewrote the static map binding'


def test_cargo_blocking_is_supported_by_direct_depth_and_recent_detection():
    monitor=PortalObservations(fixture())
    cargo=dict(label='goods',radius=.4,pose={'position':[3.5,2.,.5]})
    feed(monitor,6.,[cargo])
    assert monitor.active(10.4)[0]['state']=='open','detection alone closed an entry'
    feed(monitor,3.5,[cargo],start=11.)
    assert monitor.active(11.4)[0]['state']=='clutter_blocked'
    assert monitor.active(50.)[0]['blocked'] and not monitor.active(50.)[0]['visible']


def test_person_expires_but_does_not_clear_a_preexisting_closed_door():
    monitor=PortalObservations(fixture());person=dict(label='person',radius=.4,pose={'position':[3.5,2.,.8]})
    feed(monitor,3.5,[person]);assert monitor.active(10.4)[0]['state']=='person_blocked'
    assert not monitor.active(14.)[0]['blocked']
    feed(monitor,3.5,start=15.);feed(monitor,3.5,[person],start=16.)
    assert monitor.active(30.)[0]['state']=='door_closed' and monitor.active(30.)[0]['blocked']


def test_out_of_view_never_invents_door_state():
    monitor=PortalObservations(fixture())
    for t in (10.,10.2,10.4):
        f=frame(t);f['visibility_camera']['quaternion_xyzw']=[0.,0.,0.,1.];monitor.ingest(f,t)
    assert monitor.active(10.4)[0]['state']=='unknown'


def test_centered_cargo_can_block_robot_clearance_without_filling_half_the_door():
    monitor=PortalObservations(fixture());cargo=dict(label='goods',radius=.3,pose={'position':[3.5,2.,.3]})
    for t in (10.,10.2,10.4):
        f=frame(t,entities=[cargo]);depth=np.full((240,320),6.);depth[:,149:172]=3.5
        f['survey_depth']=conservative_depth(depth,stride=1);monitor.ingest(f,t)
    state=monitor.active(10.4)[0]
    assert state['state']=='clutter_blocked' and state['blocked']
    assert state['available_width_m']<2*monitor.model.envelope+monitor.model.grid.resolution*np.sqrt(2)


def test_carton_face_in_front_of_gate_blocks_its_swept_robot_envelope():
    monitor=PortalObservations(fixture())
    cargo=dict(label='goods',radius=.4,pose={'position':[3.18,2.,.3]})
    feed(monitor,3.18,[cargo])
    assert monitor.active(10.4)[0]['state']=='clutter_blocked'


def test_unknown_strip_that_could_fit_the_robot_prevents_new_closure():
    model=fixture();model.semantic['portals'][0]['gate_polygon']=[[3.4,0.],[3.6,0.],[3.6,4.],[3.4,4.]]
    monitor=PortalObservations(model)
    for t in (10.,10.2,10.4):
        f=frame(t);depth=np.full((240,320),3.5);depth[:,:98]=np.nan
        f['survey_depth']=conservative_depth(depth,stride=1);monitor.ingest(f,t)
    assert monitor.active(10.4)[0]['state']=='unknown'
