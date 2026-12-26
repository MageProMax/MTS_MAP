"""Isolated conservative topology experiment on factory v3.

Keep every portal in the semantic registry. An invalid nominal anchor cannot be
used as a seed. Protect its entire gate on the conservative profile until a
separate traversal test is available. Never infer physical disconnection from
this additional restriction. Does not alter MTS or output a live bundle.
"""
from pathlib import Path
import json
import math

import numpy as np
from scipy.ndimage import label
from rm_mts_map.metric import MetricGrid, file_hash, digest
from rm_mts_map.model import annotations, polygon_mask
from rm_mts_map.topology import extract

BASE = Path(__file__).resolve().parents[3]/"src/rm_bnrobot_nav/maps/map_fire/mts/bundle_factory_v3"


def source():
    meta = json.loads((BASE/"manifest.json").read_text())
    for name, expected in meta["files"].items():
        assert file_hash(BASE/name) == expected
    with np.load(BASE/"metric.npz", allow_pickle=False) as raw:
        grid=MetricGrid(raw["data"],float(raw["resolution"]),raw["origin"].tolist())
    assert grid.revision==meta["map_version"]["metric_revision"]
    sem=annotations(json.loads((BASE/"semantic.json").read_text()),grid,meta["sources"]["pcd_sha256"])
    assert digest(sem)==meta["map_version"]["semantic_revision"]
    assert not meta["closed_portals"]
    return grid, sem, meta


def masks(grid, sem, margin, manual_closed=()):
    """Both masks honor hard constraints. Unverified anchors narrow only
    the conservative mask. Directly computed on a fixed structural map.
    """
    registry={p["id"]:p for p in sem["portals"]}
    if not set(manual_closed)<=set(registry):
        raise ValueError("unregistered closure")
    upper = grid.safe_mask(margin)
    for r in sem["regions"]:
        if r["traversability"] in ("avoid","blocked") or r["risk"]>=.7:
            upper &= ~polygon_mask(grid,r["polygon"],margin)
    gates={k:polygon_mask(grid,v["gate_polygon"],margin) for k,v in registry.items()}
    for k in manual_closed:
        upper &= ~gates[k]
    lower=upper.copy()
    states={k:"MANUAL_CLOSED" for k in manual_closed}
    # If one gate's exclusion overlaps another anchor, repeat to closure.
    while True:
        invalid=[k for k,p in registry.items() if k not in states and not lower[grid.cell(p["position"])]]
        if not invalid:
            break
        for k in invalid:
            lower &= ~gates[k]
            states[k]="UNVERIFIED_FOR_PROFILE"
    assert np.all(~lower | upper)
    return lower,upper,states,gates


def check():
    grid,sem,meta = source()
    assert [x["id"] for x in sem["portals"]]==["door_d1"]
    door=sem["portals"][0]
    rc=grid.cell(door["position"])
    uncertainty=meta["annotation_uncertainty_m"]
    p=[11.625,-13.075]
    dest=[-.8,-17.4]
    profiles=[]
    for radius in (.45,.55,.60,.65):
        envelope=radius+uncertainty
        lower,upper,states,gates=masks(grid,sem,envelope)
        locked,locked_upper,manual,_=masks(grid,sem,envelope,("door_d1",))
        assert not (locked_upper & gates["door_d1"]).any() and not (locked & gates["door_d1"]).any()
        assert manual=={"door_d1":"MANUAL_CLOSED"}
        assert np.all(~locked | lower)
        seeds=[x for x in sem["portals"] if x["id"] not in states]
        graph=extract(grid,lower,sem["regions"],seeds,meta["node_spacing_m"],envelope)
        assert set(graph["portal_nodes"])=={s["id"] for s in seeds}
        assert not any(np.any(lower & gates[k]) for k in states)
        for edge in graph["edges"]:
            grid.validate_path(edge["path"],lower)
        def connected(mask):
            comp,_=label(mask)
            a,b=comp[grid.cell(p)],comp[grid.cell(dest)]
            return bool(a!=0 and a==b)
        assert connected(lower) and connected(upper)
        if radius==.45:
            original=json.loads((BASE/"graph.json").read_text())
            # MTSMap.graph_snapshot augments each validated edge with "available".
            assert graph["nodes"] == original["nodes"]
            assert [dict(edge,available=True) for edge in graph["edges"]] == original["edges"]
        profiles.append(dict(radius_m=radius, d1=states.get("door_d1","REGISTERED_ANCHOR"),
             d1_envelope_valid=bool(upper[rc]), protected_extra_cells=int((upper&~lower).sum()),
             manual_close_upper_gate_cells=int((locked_upper&gates["door_d1"]).sum()),
             nodes=len(graph["nodes"]),edges_validated=len(graph["edges"]),
             components=graph["components"],example_pair_connected_on_structural_grid=connected(lower)))
    assert digest(sem)==meta["map_version"]["semantic_revision"]
    return dict(scope="Static structural grid. Offline conservative experiment only, no dynamic clutter or actuation.",
                source_revision=meta["map_version"]["revision"], d1_registered=door["position"],
                d1_cell_center=grid.world(rc),d1_cell_clearance_m=round(float(grid.clearance[rc]),6),
                d1_max_nominal_radius_m=round(float(grid.clearance[rc])-uncertainty-grid.resolution/math.sqrt(2),6),
                registry_after=[p["id"] for p in sem["portals"]], original_45_nodes_and_edges_match=True,
                example_P=p,example_A=dest,profiles=profiles)


if __name__=="__main__":
    print(json.dumps(check(),indent=2,allow_nan=False))
