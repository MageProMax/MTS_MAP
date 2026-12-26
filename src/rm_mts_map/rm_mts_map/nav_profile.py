"""Derive a conservative Nav2 circular footprint from the MTS contract."""
import copy
import math


def navigation_profile(parameters, model, center_mask=False):
    result = copy.deepcopy(parameters)
    # MTS EDT bounds both the obstacle cell and the traversed center cell.
    # Include both half diagonals rather than weakening the MTS path validator.
    # One further cell keeps diagonal side cells inside the MTS supercover
    # envelope when the planner changes its route during execution.
    required = model.radius + model.uncertainty + (math.sqrt(2)+1)*model.grid.resolution
    if center_mask:
        # The final semantic layer supplies MTS's already footprint-expanded
        # center-space mask. Do not inflate that mask a second time.
        required=model.envelope
    budgets = {}
    for name in ('global_costmap', 'local_costmap'):
        config = result[name][name]['ros__parameters']
        if config.get('footprint') not in (None, '', '[]', []):
            raise ValueError('MTS circular profile cannot override a custom polygon footprint')
        radius = float(config.get('robot_radius', 0.))
        if not math.isfinite(radius) or radius <= 0:
            raise ValueError('base Nav2 config requires a finite positive circular radius')
        config['robot_radius'] = max(radius, required)
        inflation = config['inflation_layer']
        inflation['inflation_radius'] = max(float(inflation['inflation_radius']),
            config['robot_radius'] + float(config.get('footprint_padding', 0.)) + float(config['resolution']))
        if center_mask:
            inflation['inflation_radius']=max(.8,inflation['inflation_radius'])
            config['plugins']=[p for p in config['plugins'] if p!='semantic_risk_layer']+['semantic_risk_layer']
        budgets[name] = dict(robot_radius_m=config['robot_radius'],
            footprint_padding_m=float(config.get('footprint_padding', 0.)),
            inflation_radius_m=inflation['inflation_radius'])
    result['planner_server']['ros__parameters']['GridBased']['allow_unknown'] = False
    # NavFn's gradient interpolation can cut across an inscribed-cost cell at
    # a corner. Use a cell-checked planar planner and retain its checked path;
    # MPPI performs the continuous local motion control.
    result['planner_server']['ros__parameters']['GridBased'].update(
        plugin='nav2_smac_planner/SmacPlanner2D',smooth_path=False,tolerance=.25)
    if center_mask:
        result['planner_server']['ros__parameters']['GridBased'].update(motion_model_for_search='VON_NEUMANN')
    return result, dict(map_version=model.version, mts_robot_radius_m=model.radius,
        annotation_uncertainty_m=model.uncertainty, metric_resolution_m=model.grid.resolution,
        minimum_planning_radius_m=required, mts_center_mask_required=center_mask,costmaps=budgets)
