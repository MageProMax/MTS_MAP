#!/usr/bin/env python3
"""Evaluate existing COCO8 val images or an explicitly annotated manifest."""
import argparse
import json
import time
from pathlib import Path
import cv2
import numpy as np
from rm_visual_perception.detectors import YoloDetector
from rm_visual_perception.core import project_bbox, transform_point
from rm_visual_perception.evaluation import evaluate


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--weights', required=True)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument('--coco8-root')
    group.add_argument('--manifest', help='JSON {frames:[{image,annotations,depth_npy?,intrinsics?,optical_to_map?}]}')
    parser.add_argument('--device', default='cpu')
    parser.add_argument('--confidence', type=float, default=.35)
    parser.add_argument('--split',choices=['train','val','test'],default='test')
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    detector = YoloDetector(args.weights, args.device, args.confidence)
    if args.coco8_root:
        root = Path(args.coco8_root).resolve()
        frames = []
        for path in sorted((root/'images'/'val').glob('*.jpg')):
            image = cv2.imread(str(path))
            h, w = image.shape[:2]
            annotations = []
            for line in (root/'labels'/'val'/(path.stem+'.txt')).read_text().splitlines():
                cls, cx, cy, bw, bh = map(float, line.split())
                annotations.append(dict(label=detector.model.names[int(cls)],
                    bbox_xywh=[(cx-bw/2)*w, (cy-bh/2)*h, bw*w, bh*h]))
            frames.append(dict(image=str(path), annotations=annotations))
    else:
        manifest = Path(args.manifest).resolve()
        payload = json.loads(manifest.read_text())
        if payload.get('annotation_status') not in ('reviewed','simulator_geometry_depth_verified'):
            raise ValueError('manifest requires reviewed or independently geometry-verified annotations')
        frames = [frame for frame in payload['frames'] if frame.get('split',args.split)==args.split]
        for frame in frames:
            for key in ('image', 'depth_npy'):
                if key in frame: frame[key] = str(manifest.parent/frame[key])
    if not frames:
        raise ValueError('no annotated frames; cannot report detection accuracy')
    records = []
    for frame in frames:
        image = cv2.imread(frame['image'])
        if image is None: raise ValueError('cannot read '+frame['image'])
        start = time.perf_counter()
        predictions = detector.detect(image)
        elapsed = (time.perf_counter()-start)*1000
        if 'depth_npy' in frame and 'optical_to_map' in frame:
            depth = np.load(frame['depth_npy'], allow_pickle=False)
            k = np.asarray(frame['intrinsics']).reshape(3, 3)
            transform = frame['optical_to_map']
            for pred in predictions:
                try:
                    optical, _ = project_bbox(depth, pred['bbox_xywh'], k)
                    pred['map_position'] = transform_point(optical, transform['translation'], transform['quaternion_xyzw'])
                except ValueError as exc:
                    pred['projection_rejected'] = str(exc)
        records.append(dict(image=frame['image'], predictions=predictions,
                            annotations=frame['annotations'], inference_ms=elapsed))
    report = dict(model_sha256=detector.sha256, device=args.device, confidence=args.confidence,
                  dataset_kind='coco8_val_smoke_not_independent_benchmark' if args.coco8_root else payload.get('annotation_status','annotated_manifest'),
                  split='val' if args.coco8_root else args.split,
                  metrics=evaluate(records), records=records)
    # Generated evaluation artifact, not source code.
    with open(args.output, 'x') as stream:
        json.dump(report, stream, ensure_ascii=False, indent=2, allow_nan=False)
    print(json.dumps(report['metrics'], ensure_ascii=False, indent=2))


if __name__ == '__main__': main()
