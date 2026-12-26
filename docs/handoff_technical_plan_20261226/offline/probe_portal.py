"""Observe a synthetic narrowing through project code, without ROS nodes or hardware."""
import json
import math
from contextlib import closing
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "src/rm_mts_map/test"))
from test_mts_map import fixture
from test_portal_observation import frame
from rm_mts_map.online import OnlineSemantics
from rm_visual_perception.inspection import conservative_depth, project_samples
from rm_semantic_memory.store import SemanticStore


def probe():
    model = fixture()  # Project's 0.2 m test robot and a 1.4 m registered gate.
    online = OnlineSemantics(model, "probe-session", "lidar")
    rows = []
    for t0, edge in [(10., 0), (12., 147)]:
        for t in (t0, t0+.2, t0+.4):
            packet = frame(t)
            depths = np.full((240, 320), 6.)
            depths[:, :edge] = 3.5
            packet.update(survey_depth=conservative_depth(depths, stride=1),
                          map_id=model.map_id, frame_id="map",
                          source="rgbd_visual_observation", status="ok",
                          stamp=dict(sec=int(t), nanosec=round(1e9*(t-int(t)))))
            online.ingest(packet, t)
        entry = online.portals.active(t)[0]
        rows.append(dict(t=t, state=entry["state"], blocked=entry["blocked"],
                         clear_m=round(entry["available_width_m"], 4),
                         revision=online.revision(t)))

    latest = online.portals.active(20.)[0]
    scene = model.snapshot(12.4)
    scene.update(source_session="probe-session", portal_observations=online.portals.active(12.4))
    with closing(SemanticStore(":memory:")) as mem:
        mem.ingest(scene, 12.4)
        answer = mem.query(dict(kind="region", map_id=model.map_id, limit=50), 12.4)
        door = next(row["fact"] for row in answer["results"] if row["fact"]["id"] == "door")
    threshold = 2*(.50+model.uncertainty) + model.grid.resolution*math.sqrt(2)
    assert rows[0]["clear_m"] > threshold > rows[1]["clear_m"]
    assert rows[0]["state"] == rows[1]["state"] == "open"
    assert rows[0]["revision"] == rows[1]["revision"]
    assert latest["state"] == "open" and not latest["visible"]
    assert "available_width_m" not in door
    # Second isolated case: a surface only at the two upper sampling bands.
    high_only = OnlineSemantics(model, "upper-session", "lidar")
    for t in (21., 21.2, 21.4):
        packet = frame(t)
        depths = np.full((240, 320), 6.)
        depths[75:118, :] = 3.5
        packet["survey_depth"] = conservative_depth(depths, stride=1)
        high_only.portals.ingest(packet, t)
    samples, _, count = high_only.portals.entry_geometry["door"]
    valid, measured, expected = project_samples(samples, packet["visibility_camera"], packet["survey_depth"])
    at_gate = (valid & (abs(measured-expected)<.22)).reshape(count, 4).sum(axis=0).tolist()
    assert at_gate == [0, 0, count, count]
    assert high_only.portals.active(t)[0]["state"] == "open"
    return dict(scope="Synthetic unit fixture only. Not a sensor or collision experiment.",
                native_radius_m=model.radius, example_loaded_radius_m=.50,
                example_low_band_threshold_m=round(threshold, 4), monitoring=rows,
                retained_at_t20=dict(state=latest["state"], visible=latest["visible"],
                                     observed_at=latest["observed_at"]),
                region_catalog_has_width=("available_width_m" in door),
                upper_bands=dict(heights_m=[.2,.6,1.05,1.45], n_columns=count,
                                 measured_at_gate_per_height=at_gate,
                                 state=high_only.portals.active(t)[0]["state"]),
                unchanged_revision=rows[0]["revision"] == rows[1]["revision"])


if __name__ == "__main__":
    print(json.dumps(probe(), ensure_ascii=False, indent=2, allow_nan=False))
