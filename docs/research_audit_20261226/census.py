"""Offline connectivity audit on one map, with fixed candidate pickup cells.
The complete map is only used to construct and check fixtures. No policy is scored.
"""
from itertools import combinations
import importlib.util
import json

import numpy as np
from scipy.ndimage import label

from drum import BASE, SOURCE, POINTS, MetricGrid, load, file_hash, shortest


def audit(r=.60):
    spec = importlib.util.spec_from_file_location('factory_raster', BASE / 'rebuild.py')
    rebuild = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(rebuild)
    source = json.loads(SOURCE.read_text())
    grid, meta = load(False)
    objects = source['obstacles']
    ids = [j for j, obj in enumerate(objects) if obj['name'] in ('Drum', 'Loose_drum')]
    assert len(ids) == 75
    a = source['checkpoint_poses_xyz']['S0'][:2]
    target = grid.cell(a)
    base = meta['robot_radius_m']
    uncertainty = meta['annotation_uncertainty_m']

    # Inflating the union of obstacles equals taking the union of inflations.
    # Cache the affected cells per drum, including overlaps. Verify the
    # decomposition against the original full-grid rasterizer below.
    keep = [obj for j, obj in enumerate(objects) if j not in ids]
    bg = rebuild.raster(keep)
    raw = {}
    inflation = {}
    blocks = np.zeros_like(bg, dtype=np.int16)
    for j in ids:
        raw[j] = rebuild.raster([objects[j]])
        single = MetricGrid(raw[j].astype(np.int8)*100, grid.resolution, grid.origin)
        inflation[j] = np.flatnonzero(~single.safe_mask(r+uncertainty) & grid.safe_mask(r+uncertainty))
        blocks.flat[inflation[j]] += 1

    def direct(removed=()):
        clutter = bg.copy()
        for k in ids:
            if k not in removed:
                clutter |= raw[k]
        return MetricGrid(np.where(clutter, 100, grid.data), grid.resolution, grid.origin)

    def reachable(mask):
        comps, _ = label(mask)
        assert comps[target] > 0
        return comps == comps[target]

    fixed = direct(ids).safe_mask(r+uncertainty)
    full = direct()
    empty = reachable(full.safe_mask(base+uncertainty))
    allowed = full.safe_mask(r+uncertainty)
    assert np.array_equal(allowed, fixed & (blocks == 0))
    eligible = empty & allowed
    original = reachable(allowed)
    trapped = eligible & ~original
    assert np.array_equal(original, eligible & original)
    by_radius = []
    for radius in (.45,.50,.55,.60,.65):
        wide = full.safe_mask(radius+uncertainty)
        if not wide[target]:
            by_radius.append(dict(radius_m=radius, target_clear=False))
            continue
        valid = empty & wide
        connected = reachable(wide)
        by_radius.append(dict(radius_m=radius, target_clear=True, eligible_cells=int(valid.sum()),
                              disconnected=int((valid & ~connected).sum())))
    def restore(*removed):
        counts = blocks.copy()
        for j in removed:
            counts.flat[inflation[j]] -= 1
        return trapped & reachable(fixed & (counts == 0))

    single = {j: restore(j) for j in ids}
    either = np.logical_or.reduce(list(single.values()))
    for j in (ids[0], 43, ids[-1]):
        assert np.array_equal(single[j], trapped & reachable(direct([j]).safe_mask(r+uncertainty)))

    joint = np.zeros_like(eligible)
    pair_only = np.zeros_like(eligible)
    synergistic = []
    for i, j in combinations(ids, 2):
        both = restore(i, j)
        assert not ((single[i] | single[j]) & ~both).any()
        extra = both & ~(single[i] | single[j])
        if extra.any():
            joint |= extra
            strict = extra & ~either
            pair_only |= strict
            synergistic.append(dict(indices=[i,j], extra_cells=int(extra.sum()),
                                    no_single_removal_suffices=int(strict.sum())))
    synergistic.sort(key=lambda t: (-t['no_single_removal_suffices'], -t['extra_cells']))
    witness = None
    if synergistic:
        i,j = synergistic[0]['indices']
        check = restore(i,j)
        candidates = check & ~either if (check & ~either).any() else check & ~(single[i] | single[j])
        # Point with most local clearance among the selected candidate cells.
        cell = np.unravel_index(np.argmax(np.where(candidates, full.clearance, -1.)), candidates.shape)
        xy = grid.world(cell)
        rows = []
        for removed in [[],[i],[j],[i,j]]:
            case = direct(removed)
            mask = case.safe_mask(r+uncertainty)
            assert np.array_equal(reachable(mask) & trapped, restore(*removed))
            for degree in (4,8):
                for radius in (base,r):
                    distance, _ = shortest(case, case.safe_mask(radius+uncertainty), degree, dict(P=xy,A=a))
                    assert (distance['A'] is not None) == (len(removed)==2 or radius==base)
                    rows.append(dict(removed=removed, radius_m=radius, neighbors=degree, metres=distance['A']))
        witness = dict(P=xy,A=a,objects={str(k): objects[k] for k in (i,j)}, cases=rows)

    # A separate test fixes the P and G3 from drum.py, not S0.
    transfer = None
    pick, delivery = grid.cell(POINTS['P']), grid.cell(POINTS['A'])
    if trapped[pick] and original[delivery]:
        alternatives = sorted(j for j in ids if single[j][pick])
        lengths = {}
        for j in alternatives:
            case = direct([j])
            lengths[str(j)] = shortest(case, case.safe_mask(r+uncertainty), 8, POINTS)[0]['A']
            assert lengths[str(j)] is not None
        transfer = dict(single_drum_alternatives_m=lengths, P=POINTS['P'], destination=POINTS['A'],
                        single_others_count=len(ids)-len(alternatives))

    def count(mask):
        return dict(cells=int(mask.sum()), square_m=round(float(mask.sum())*grid.resolution**2,4))

    return dict(scope='One offline 2D projection. Areas of centre cells, not probabilities, trials, travel or perception. '
                      'Keep endpoints fixed. Only the presence of enumerated drums changes.',
                source_sha256=file_hash(SOURCE), map_revision=meta['map_version']['revision'],
                A_S0=a, empty_radius_m=base, loaded_radius_m=r, uncertainty_m=uncertainty,
                resolution_m=grid.resolution, by_radius=by_radius, empty_reachable=count(empty),
                empty_reachable_and_loaded_endpoint_clear=count(eligible), disconnected_after_loading=count(trapped),
                recoverable_removing_one=count(either),
                drums_total=len(ids), single_drums_restoring_cells={str(j): int(u.sum()) for j,u in single.items() if u.any()},
                pairs_total=len(ids)*(len(ids)-1)//2, pairs_with_joint_only_effect=len(synergistic),
                recoverable_by_pair_but_not_either_member=count(joint),
                recoverable_by_pair_but_no_single_drum=count(pair_only),
                top_pairs=synergistic[:12], selected_witness=witness, specific_transfer=transfer)


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--radius', type=float, default=.60, choices=[.50, .55, .60, .65])
    print(json.dumps(audit(parser.parse_args().radius), indent=2, allow_nan=False))
