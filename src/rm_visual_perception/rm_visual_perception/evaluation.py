"""Class-aware one-to-one IoU evaluation. No annotations enter the detector."""
import math
import numpy as np


def iou(a, b):
    ax, ay, aw, ah = a; bx, by, bw, bh = b
    if min(aw, ah, bw, bh) <= 0 or not all(math.isfinite(v) for v in (*a, *b)):
        raise ValueError('invalid bounding box')
    intersection = max(0., min(ax+aw, bx+bw)-max(ax, bx))*max(0., min(ay+ah, by+bh)-max(ay, by))
    return intersection/(aw*ah+bw*bh-intersection)


def match_frame(predictions, annotations, threshold=.5):
    """Greedy descending-score matching, each GT used once, same class only."""
    remaining, matches, false_positives = set(range(len(annotations))), [], []
    for p in sorted(range(len(predictions)), key=lambda i: -predictions[i]['score']):
        candidates = [(iou(predictions[p]['bbox_xywh'], annotations[g]['bbox_xywh']), g)
                      for g in remaining if predictions[p]['label'] == annotations[g]['label']]
        overlap, g = max(candidates, default=(0., -1))
        if overlap >= threshold:
            remaining.remove(g)
            matches.append((p, g, overlap))
        else:
            false_positives.append(p)
    return matches, false_positives, sorted(remaining)


def distribution(values):
    if not values:
        return {'samples': 0, 'mean': None, 'p50': None, 'p95': None, 'max': None}
    a = np.asarray(values, dtype=float)
    if not np.isfinite(a).all():
        raise ValueError('nonfinite metric')
    return dict(samples=len(values), mean=float(a.mean()), p50=float(np.percentile(a, 50)),
                p95=float(np.percentile(a, 95)), max=float(a.max()))


def evaluate(records, threshold=.5):
    counts, errors, latencies, frames = {}, [], [], []
    for record in records:
        pred, gt = record['predictions'], record['annotations']
        matches, fp, fn = match_frame(pred, gt, threshold)
        for obj in pred+gt:
            counts.setdefault(obj['label'], dict(tp=0, fp=0, fn=0))
        for p, g, _ in matches:
            counts[pred[p]['label']]['tp'] += 1
            # Compare only a corresponding visible surface point, never a model origin.
            if 'map_position' in pred[p] and 'surface_map_position' in gt[g]:
                errors.append(float(np.linalg.norm(np.asarray(pred[p]['map_position'])-gt[g]['surface_map_position'])))
        for p in fp: counts[pred[p]['label']]['fp'] += 1
        for g in fn: counts[gt[g]['label']]['fn'] += 1
        if 'inference_ms' in record: latencies.append(record['inference_ms'])
        frames.append(dict(image=record.get('image'), tp=len(matches), fp=len(fp), fn=len(fn), matches=matches))
    total = {k: sum(c[k] for c in counts.values()) for k in ('tp', 'fp', 'fn')}
    for c in [total, *counts.values()]:
        c['precision'] = c['tp']/(c['tp']+c['fp']) if c['tp']+c['fp'] else None
        c['recall'] = c['tp']/(c['tp']+c['fn']) if c['tp']+c['fn'] else None
    return dict(iou_threshold=threshold, total=total, by_class=counts, frames=frames,
                inference_ms=distribution(latencies), surface_position_error_m=distribution(errors),
                note='Single-threshold diagnostic, NOT mAP; zero 3D samples means unmeasured, not zero error.')
