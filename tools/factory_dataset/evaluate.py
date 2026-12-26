#!/usr/bin/env python3
"""Use the production detector adapter; select threshold on val, report test FP/FN."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys
import time
import cv2

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src/rm_visual_perception'))
from rm_visual_perception.detectors import YoloDetector
from rm_visual_perception.evaluation import evaluate
from geometry import CLASSES


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--dataset',type=Path,required=True);p.add_argument('--weights',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True);args=p.parse_args()
    assert not args.output.exists(),'preserve the previous evaluation'
    args.dataset=args.dataset.resolve();args.weights=args.weights.resolve()
    os.environ.setdefault('YOLO_CONFIG_DIR',str(ROOT/'artifacts/factory_perception/ultralytics_config'))
    os.environ.setdefault('MPLCONFIGDIR','/tmp/factory_detector_matplotlib')
    manifest=json.loads((args.dataset/'manifest.json').read_text())
    assert manifest['annotation_status']=='simulator_geometry_depth_verified'
    splits={name:[f for f in manifest['frames'] if f['split']==name] for name in ('train','val','test')}
    hashes={name:{hashlib.sha256((args.dataset/f['image']).read_bytes()).hexdigest() for f in frames} for name,frames in splits.items()}
    assert not (hashes['train']&hashes['test'] or hashes['train']&hashes['val'] or hashes['test']&hashes['val'])
    detector=YoloDetector(args.weights,'cpu',.05,threads=4)
    assert set(detector.model.names.values())==set(CLASSES)
    def infer(frames):
        records=[]
        for frame in frames:
            image=cv2.imread(str(args.dataset/frame['image']));started=time.perf_counter()
            predictions=detector.detect(image)
            records.append(dict(image=frame['image'],capture_group=frame['capture_group'],predictions=predictions,
                annotations=frame['annotations'],inference_ms=(time.perf_counter()-started)*1000))
        return records
    def filter_records(records,confidence):
        return [{**r,'predictions':[p for p in r['predictions'] if p['score']>=confidence]} for r in records]
    val=infer(splits['val']);choices=[]
    for confidence in (.2,.3,.4,.5,.6):
        metrics=evaluate(filter_records(val,confidence));f1=[]
        for label in CLASSES:
            c=metrics['by_class'].get(label,{});precision=c.get('precision') or 0.;recall=c.get('recall') or 0.
            f1.append(2*precision*recall/(precision+recall) if precision+recall else 0.)
        choices.append(dict(confidence=confidence,macro_f1=sum(f1)/6,metrics=metrics))
    selected=max(choices,key=lambda c:(c['macro_f1'],c['confidence']))
    records=filter_records(infer(splits['test']),selected['confidence']);metrics=evaluate(records)
    standard=detector.model.val(data=str(args.dataset/'data.yaml'),split='test',device='cpu',imgsz=640,
        batch=8,workers=0,plots=True,verbose=False,project=str(args.output.parent),name=args.output.stem+'_standard')
    report=dict(schema_version='1.0',detector='factory_yolo_six_class_v1',classes=list(CLASSES),
        model_path=str(args.weights),model_sha256=detector.sha256,confidence=selected['confidence'],
        image_size=640,max_detections=32,device='cpu',threads=4,split_sizes={k:len(v) for k,v in splits.items()},
        split_protocol=manifest['split_protocol'],split_image_hashes_disjoint=True,
        dataset_manifest_sha256=hashlib.sha256((args.dataset/'manifest.json').read_bytes()).hexdigest(),
        annotation_status=manifest['annotation_status'],val_confidence_search=choices,
        test_metrics=metrics,test_records=records,standard_test_map50=float(standard.box.map50),
        standard_test_map50_95=float(standard.box.map),
        limitations=['In-domain simulated viewpoint holdout; same factory/assets, not a real-world benchmark.',
                     'Labels use authored geometry and rendered depth, independently of the detector.',
                     'Counts are frame-level boxes, not distinct physical-object totals.',
                     'Model confidence is not calibrated probability.'])
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(dict(confidence=report['confidence'],test_metrics=metrics,
        map50=report['standard_test_map50'],map50_95=report['standard_test_map50_95']),ensure_ascii=False,indent=2),flush=True)

if __name__=='__main__':main()
