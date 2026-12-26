import copy
import math
import unittest

from rm_mts_map.nav_profile import navigation_profile
from test_mts_map import fixture


def base():
    config=dict(robot_radius=.43,footprint_padding=.02,resolution=.05,
                inflation_layer=dict(inflation_radius=.5))
    return dict(global_costmap=dict(global_costmap=dict(ros__parameters=copy.deepcopy(config))),
        local_costmap=dict(local_costmap=dict(ros__parameters=copy.deepcopy(config))),
        planner_server=dict(ros__parameters=dict(GridBased=dict(allow_unknown=True))))


class NavigationProfileTests(unittest.TestCase):
    def test_profile_includes_uncertainty_and_two_cell_surface_bounds(self):
        model=fixture();model.uncertainty=.05
        original=base();unchanged=copy.deepcopy(original)
        profile,budget=navigation_profile(original,model)
        self.assertEqual(original,unchanged)
        for name in ('global_costmap','local_costmap'):
            config=profile[name][name]['ros__parameters']
            required=model.radius+.05+math.sqrt(2)*model.grid.resolution
            self.assertGreaterEqual(config['robot_radius'],required)
            self.assertGreater(config['inflation_layer']['inflation_radius'],config['robot_radius']+.02)
        self.assertFalse(profile['planner_server']['ros__parameters']['GridBased']['allow_unknown'])
        self.assertEqual(profile['planner_server']['ros__parameters']['GridBased']['plugin'],'nav2_smac_planner/SmacPlanner2D')
        self.assertFalse(profile['planner_server']['ros__parameters']['GridBased']['smooth_path'])
        self.assertEqual(budget['map_version'],model.version)

    def test_profile_never_shrinks_existing_safety_envelope(self):
        parameters=base()
        for name in ('global_costmap','local_costmap'):
            parameters[name][name]['ros__parameters'].update(robot_radius=.8)
            parameters[name][name]['ros__parameters']['inflation_layer']['inflation_radius']=1.2
        profile,_=navigation_profile(parameters,fixture())
        for name in ('global_costmap','local_costmap'):
            config=profile[name][name]['ros__parameters']
            self.assertEqual(config['robot_radius'],.8)
            self.assertEqual(config['inflation_layer']['inflation_radius'],1.2)

    def test_custom_polygon_is_not_silently_replaced_by_circle(self):
        parameters=base()
        parameters['global_costmap']['global_costmap']['ros__parameters']['footprint']='[[0,0],[1,0],[0,1]]'
        with self.assertRaises(ValueError):navigation_profile(parameters,fixture())

    def test_explicit_center_mask_is_not_inflated_twice(self):
        parameters=base();model=fixture()
        for name in ('global_costmap','local_costmap'):
            parameters[name][name]['ros__parameters']['plugins']=['obstacle_layer','semantic_risk_layer','inflation_layer']
        profile,budget=navigation_profile(parameters,model,center_mask=True)
        self.assertTrue(budget['mts_center_mask_required'])
        for name in ('global_costmap','local_costmap'):
            config=profile[name][name]['ros__parameters']
            self.assertEqual(config['plugins'][-1],'semantic_risk_layer')
            self.assertEqual(config['robot_radius'],max(.43,model.envelope))
        self.assertEqual(profile['planner_server']['ros__parameters']['GridBased']['motion_model_for_search'],'VON_NEUMANN')
