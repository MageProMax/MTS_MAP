#!/usr/bin/env python3
"""Train the local six-class detector; choose confidence on val, evaluate test once."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys
import time
import cv2
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src/rm_visual_perception'))
from rm_visual_perception.evaluation import evaluate
from geometry import CLASSES


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset',type=Path,required=True);parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--epochs',type=int,default=60);parser.add_argument('--device',default='0')
    parser.add_argument('--batch',type=int,default=8);parser.add_argument('--image-size',type=int,default=640)
    parser.add_argument('--threads',type=int,default=8);parser.add_argument('--workers',type=int,default=0)
    parser.add_argument('--weights',type=Path,default=ROOT/'artifacts/vision/models/yolo11n.pt')
    parser.add_argument('--skip-test',action='store_true',help='train/val only; do not consume the held-out test set')
    args=parser.parse_args();args.dataset=args.dataset.resolve();args.output=args.output.resolve()
    assert not args.output.exists(),'use a new output version'
    os.environ.setdefault('YOLO_CONFIG_DIR',str(ROOT/'artifacts/factory_perception/ultralytics_config'))
    os.environ.setdefault('MPLCONFIGDIR','/tmp/factory_detector_matplotlib')
    import torch
    from ultralytics import YOLO,settings
    torch.set_num_threads(args.threads);settings.update({'sync':False})
    data=json.loads((args.dataset/'manifest.json').read_text())
    assert data['annotation_status']=='simulator_geometry_depth_verified'
    assert tuple(data['classes'])==CLASSES
    splits={split:[f for f in data['frames'] if f['split']==split] for split in ('train','val','test')}
    assert all(splits.values())
    for a,b in [('train','val'),('train','test'),('val','test')]:
        assert not ({f['capture_group'] for f in splits[a]}&{f['capture_group'] for f in splits[b]})
        assert not ({hashlib.sha256((args.dataset/f['image']).read_bytes()).hexdigest() for f in splits[a]}&
                    {hashlib.sha256((args.dataset/f['image']).read_bytes()).hexdigest() for f in splits[b]})
    model=YOLO(str(args.weights))
    started=time.monotonic()
    model.train(data=str(args.dataset/'data.yaml'),epochs=args.epochs,imgsz=args.image_size,
        batch=args.batch,device=args.device,workers=args.workers,seed=20261028,deterministic=True,
        cache='ram',project=str(args.output.parent),name=args.output.name,exist_ok=False,
        patience=18,amp=False,close_mosaic=10,mosaic=.7,fliplr=.5,flipud=0.,
        degrees=3.,translate=.1,scale=.35,hsv_h=.008,hsv_s=.25,hsv_v=.25,
        plots=True,save=True,verbose=False)
    weights=args.output/'weights/best.pt';assert weights.is_file()
    if args.skip_test:
        (args.output/'training_manifest.json').write_text(json.dumps(dict(
            model_path=str(weights),model_sha256=hashlib.sha256(weights.read_bytes()).hexdigest(),
            source_model_sha256=hashlib.sha256(args.weights.read_bytes()).hexdigest(),
            split_sizes={k:len(v) for k,v in splits.items()},test_evaluated=False,
            elapsed_s=time.monotonic()-started),indent=2)+'\n')
        return
    model=YOLO(str(weights))
    def predictions(frames):
        records=[]
        for frame in frames:
            image=cv2.imread(str(args.dataset/frame['image']));begin=time.perf_counter()
            result=model.predict(image,conf=.05,iou=.55,imgsz=args.image_size,device=args.device,
                                 max_det=128,verbose=False)[0]
            pred=[]
            for box,score,cls in zip(result.boxes.xyxy.cpu().numpy(),result.boxes.conf.cpu().numpy(),result.boxes.cls.cpu().numpy()):
                x,y,x1,y1=map(float,box)
                pred.append(dict(label=result.names[int(cls)],score=float(score),bbox_xywh=[x,y,x1-x,y1-y]))
            records.append(dict(image=frame['image'],capture_group=frame['capture_group'],predictions=pred,
                annotations=frame['annotations'],inference_ms=(time.perf_counter()-begin)*1000))
        return records
    def filtered(records,threshold):
        return [{**r,'predictions':[p for p in r['predictions'] if p['score']>=threshold]} for r in records]
    val=predictions(splits['val']);choices=[]
    for threshold in (.2,.3,.4,.5,.6):
        metrics=evaluate(filtered(val,threshold));scores=[]
        for label in CLASSES:
            c=metrics['by_class'].get(label,{});p=c.get('precision') or 0.;r=c.get('recall') or 0.
            scores.append(2*p*r/(p+r) if p+r else 0.)
        choices.append(dict(confidence=threshold,macro_f1=sum(scores)/len(scores),metrics=metrics))
    selected=max(choices,key=lambda c:(c['macro_f1'],c['confidence']))
    # No threshold or checkpoint selection uses the test split.
    test=filtered(predictions(splits['test']),selected['confidence'])
    metrics=evaluate(test)
    standard=model.val(data=str(args.dataset/'data.yaml'),split='test',device=args.device,
        imgsz=args.image_size,batch=args.batch,plots=True,verbose=False,
        project=str(args.output),name='test_standard')
    report=dict(schema_version='1.0',detector='factory_yolo_six_class_v1',classes=list(CLASSES),
        model_path=str(weights),model_sha256=hashlib.sha256(weights.read_bytes()).hexdigest(),
        source_model_sha256=hashlib.sha256(args.weights.read_bytes()).hexdigest(),
        dataset_manifest_sha256=hashlib.sha256((args.dataset/'manifest.json').read_bytes()).hexdigest(),
        split_sizes={k:len(v) for k,v in splits.items()},split_protocol=data['split_protocol'],
        device=args.device,confidence=selected['confidence'],val_confidence_search=choices,
        test_metrics=metrics,test_records=test,training_elapsed_s=time.monotonic()-started,
        standard_test_map50=float(standard.box.map50),standard_test_map50_95=float(standard.box.map),
        limitations=['Same simulated factory/assets across splits; no claim of real-world detection accuracy.',
                     'Labels use authored geometry and rendered depth with independent visual spot checks.',
                     'Runtime predictions consume RGB only; no simulator names, coordinates or masks.'])
    (args.output/'evaluation.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({k:report[k] for k in ('model_path','confidence','test_metrics','standard_test_map50')},ensure_ascii=False),flush=True)

if __name__=='__main__':main()
