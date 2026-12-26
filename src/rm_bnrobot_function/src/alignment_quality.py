#!/usr/bin/env python3
"""Evaluate supplied SE(2) against >=3 distinct held-out 2D landmarks.

JSON: {translation_xy:[x,y], yaw:radians, checkpoints:[{world:[x,y],map:[x,y]}]}.
Checkpoints must be independently annotated; calibration samples are not valid ground truth.
"""
import argparse
import json
import math
from pathlib import Path


def evaluate(data):
    tx,ty=map(float,data['translation_xy']);yaw=float(data['yaw'])
    checkpoints=data['checkpoints']
    if not all(math.isfinite(v) for v in (tx,ty,yaw)) or not 3 <= len(checkpoints) <= 10000:
        raise ValueError('finite transform and 3..10000 independent checkpoints required')
    errors=[];worlds=set()
    for point in checkpoints:
        x,y=map(float,point['world']);mx,my=map(float,point['map'])
        if not all(math.isfinite(v) for v in (x,y,mx,my)) or (x,y) in worlds:
            raise ValueError('landmarks must be finite and distinct')
        worlds.add((x,y))
        errors.append(math.hypot(math.cos(yaw)*x-math.sin(yaw)*y+tx-mx,
                                 math.sin(yaw)*x+math.cos(yaw)*y+ty-my))
    ordered=sorted(errors)
    return dict(samples=len(errors),rmse_m=math.sqrt(sum(e*e for e in errors)/len(errors)),
        max_error_m=max(errors),p95_error_m=ordered[math.ceil(.95*len(errors))-1],errors_m=errors,
        transform=dict(translation_xy=[tx,ty],yaw=yaw),
        method='held-out landmark residual; independence of annotations must be established separately')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('checkpoints')
    parser.add_argument('--output')
    args=parser.parse_args()
    result=evaluate(json.loads(Path(args.checkpoints).read_text()))
    encoded=json.dumps(result,indent=2)+'\n'
    if args.output:
        path=Path(args.output)
        with path.open('x') as stream:stream.write(encoded)
    print(encoded,end='')
