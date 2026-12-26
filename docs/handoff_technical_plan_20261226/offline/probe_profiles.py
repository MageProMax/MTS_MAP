"""Read-only reconstruction on the factory structural prior, no running nodes."""
from pathlib import Path
import json
import math
import yaml
import numpy as np
from rm_mts_map.bundle import load_bundle
from rm_mts_map.model import MTSMap
from rm_mts_map.nav_profile import navigation_profile
from rm_mts_map.portal_observation import functional_entrances

ROOT = Path(__file__).resolve().parents[3]
FACTORY = ROOT / "src/rm_bnrobot_nav/maps/map_fire"


def probe():
    model0, manifest = load_bundle(FACTORY/"mts/bundle_factory_v3")
    params = yaml.safe_load((FACTORY/"nav2_params_no_mts.yaml").read_text())
    base = model0.grid
    native = manifest["robot_radius_m"]
    assert native == .45 and not model0.closed
    previous = None
    profiles = []
    for radius in (native,.55,.60,.65):
        envelope = radius+model0.uncertainty
        possible = base.safe_mask(envelope)
        blocked_anchors = [p["id"] for p in model0.semantic["portals"] if not possible[base.cell(p["position"])]]
        if previous is not None:
            assert not np.any(possible & ~previous)
        previous = possible
        row = dict(radius_m=radius, envelope_m=round(envelope,6),
                   gate_min_m=round(2*envelope+math.sqrt(2)*base.resolution,6),
                   metric_mask_cells=int(possible.sum()), invalid_portal_anchors=blocked_anchors)
        profiles.append(row)
        try:
            model = model0 if radius==native else MTSMap(
                base, model0.semantic, model0.pcd_hash, radius, model0.spacing)
        except ValueError as err:
            if not blocked_anchors or "portal has insufficient clearance" not in str(err):
                raise
            row["topology_error"] = str(err)
            continue
        cfg, budget = navigation_profile(params, model, center_mask=True)
        assert not np.any(model.mask & ~possible)
        assert model.version["metric_revision"] == model0.version["metric_revision"]
        entries = functional_entrances(model)
        row.update(topology_revision=model.version["topology_revision"],
                   nodes=len(model.nodes),edges=len(model.active_edges),
                   components=model.graph["components"], entrance_count=len(entries),
                   costmaps=budget["costmaps"],planner_motion_model=cfg["planner_server"]
                   ["ros__parameters"]["GridBased"]["motion_model_for_search"])
    return dict(scope="In-memory, static structural map only. Not a live footprint switch.",
                source_revision=model0.version["revision"], profiles=profiles)


if __name__ == "__main__":
    print(json.dumps(probe(),ensure_ascii=False,indent=2,allow_nan=False))
