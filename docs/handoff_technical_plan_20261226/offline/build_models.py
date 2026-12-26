"""Extract monotone distance tables from archived grid cases. No current world is selected."""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2] / "research_audit_20261226"


def read(name):
    return json.loads((ROOT / (name + ".json")).read_text(encoding="utf-8"))


def build():
    gates, drum, barrier = map(read, ("gates", "drum", "handoff"))
    assert gates["map_revision"] == drum["map_revision"] == barrier["map_revision"]
    assert gates["source_sha256"] == drum["source_sha256"]
    tables = {}
    for r in (.45, .60, .65):
        key = "gates_" + str(round(100*r))
        table = {w["absent_flags_XYZ"]: [w["eight_neighbor_metres_by_radius"][str(r)], None]
                 for w in gates["worlds"]}
        tables[key] = dict(variables="XYZ", radius_m=r, points=gates["points"], distances=table)
    for record, label, source, present, var in (
            (drum, "drum", "results", "drum_present", "D"),
            (barrier, "barrier", "runs", "synthetic_barrier", "F")):
        for r in (.45,.60):
            table = {}
            for row in record[source]:
                if row["neighbors"] == 8 and row["radius_m"] == r:
                    key = "0" if row[present] else "1"
                    table[key] = [row["metres_from_P"][k] for k in ("A","B")]
            tables[label+"_"+str(round(100*r))] = dict(
                variables=var, radius_m=r,
                points={n:record["point_xy"][n] for n in ("P","A","B")}, distances=table)
    return dict(scope="Public model for small fixed 2D cases only. 1 means absent. "
                      "Distance entries are [metres to A, metres to B]. Null denotes no path or no B in the case.",
                revision=gates["map_revision"], variables={"D":43, "X":43, "Y":44, "Z":216,
                "F":"synthetic barrier, structural map only"}, tables=tables)


if __name__ == "__main__":
    print(json.dumps(build(), indent=2, ensure_ascii=False, allow_nan=False))
