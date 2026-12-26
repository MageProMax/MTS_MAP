#!/usr/bin/python3
"""Render saved held-out errors without rerunning inference or tuning on test."""
import argparse
import json
from pathlib import Path
import sys
import cv2
import numpy as np
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src/rm_visual_perception'))
from rm_visual_perception.evaluation import match_frame,iou


def main():
    p=argparse.ArgumentParser();p.add_argument('--dataset',type=Path,required=True)
    p.add_argument('--evaluation',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    args=p.parse_args();data=json.loads(args.evaluation.read_text());args.output.mkdir(parents=True,exist_ok=True)
    rows=[];examples=[];diagnostics={c:dict(small_gt=0,small_fn=0,edge_gt=0,edge_fn=0) for c in data['classes']}
    for record in data['test_records']:
        matches,fp,fn=match_frame(record['predictions'],record['annotations']);image=cv2.imread(str(args.dataset/record['image']))
        h,w=image.shape[:2]
        for index,gt in enumerate(record['annotations']):
            x,y,bw,bh=gt['bbox_xywh'];d=diagnostics[gt['label']]
            for name,condition in [('small',bw*bh<32*32),('edge',min(x,y)<2 or x+bw>w-2 or y+bh>h-2)]:
                if condition:d[name+'_gt']+=1;d[name+'_fn']+=int(index in fn)
        rows.append((record,matches,fp,fn))
    tiles=[]
    for label in data['classes']:
        def error_score(row):
            record,_,fp,fn=row
            return sum(record['annotations'][i]['label']==label for i in fn)+sum(record['predictions'][i]['label']==label for i in fp)
        record,matches,fp,fn=max(rows,key=error_score);original=cv2.imread(str(args.dataset/record['image']))
        gt_image=original.copy();pred_image=original.copy()
        for target,objects,bad,bad_color in [(gt_image,record['annotations'],fn,(0,190,240)),(pred_image,record['predictions'],fp,(40,40,245))]:
            for index,obj in enumerate(objects):
                if obj['label']!=label:continue
                x,y,bw,bh=map(int,obj['bbox_xywh']);color=bad_color if index in bad else (70,200,70)
                cv2.rectangle(target,(x,y),(x+bw,y+bh),color,2)
                text=obj['label']+(' FN' if target is gt_image and index in bad else ' FP' if target is pred_image and index in bad else '')
                cv2.putText(target,text,(x,max(13,y-3)),cv2.FONT_HERSHEY_SIMPLEX,.4,color,1,cv2.LINE_AA)
        panel=np.hstack((gt_image,pred_image));header=np.full((32,panel.shape[1],3),25,np.uint8)
        cv2.putText(header,f'{label}: GT (yellow=FN) | prediction (red=FP)  {Path(record["image"]).stem}',(8,21),cv2.FONT_HERSHEY_SIMPLEX,.52,(245,245,245),1)
        panel=np.vstack((header,panel));cv2.imwrite(str(args.output/(label+'_errors.jpg')),panel);tiles.append(cv2.resize(panel,(640,260)))
        examples.append(dict(label=label,image=record['image'],diagnostic_error_count=error_score((record,matches,fp,fn))))
    sheet=np.vstack([np.hstack(tiles[i:i+2]) for i in range(0,6,2)])
    cv2.imwrite(str(args.output/'errors_contact.jpg'),sheet)
    report=dict(confidence=data['confidence'],iou_threshold=.5,examples=examples,diagnostics=diagnostics,
        note='Error cases selected after fixed evaluation for inspection only. Small means box area <32^2 px; edge means clipped within2px. These groups overlap and are not causal labels.')
    (args.output/'review.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(report,ensure_ascii=False),flush=True)


if __name__=='__main__':main()
