#!/usr/bin/python3
"""Render annotation overlays for visual spot checks; no detector predictions."""
import argparse,json
from pathlib import Path
import cv2
import numpy as np
from geometry import CLASSES
COLORS=[(40,80,230),(230,150,45),(40,160,210),(195,90,165),(80,170,80),(70,110,165)]
def main():
 p=argparse.ArgumentParser();p.add_argument('dataset',type=Path);args=p.parse_args()
 data=json.loads((args.dataset/'manifest.json').read_text());tiles=[]
 for frame in data['frames']:
  image=cv2.imread(str(args.dataset/frame['image']))
  for a in frame['annotations']:
   x,y,w,h=map(int,a['bbox_xywh']);c=COLORS[CLASSES.index(a['label'])]
   cv2.rectangle(image,(x,y),(x+w,y+h),c,1);cv2.putText(image,a['label'],(x,max(12,y-3)),cv2.FONT_HERSHEY_SIMPLEX,.35,c,1,cv2.LINE_AA)
  (args.dataset/'review').mkdir(exist_ok=True)
  cv2.imwrite(str(args.dataset/'review'/(frame['id']+'.jpg')),image)
  small=cv2.resize(image,(320,240));cv2.putText(small,frame['id']+' '+frame['split'],(6,16),cv2.FONT_HERSHEY_SIMPLEX,.45,(255,255,255),1,cv2.LINE_AA);tiles.append(small)
 for start in range(0,len(tiles),20):
  selected=tiles[start:start+20]
  while len(selected)%4:selected.append(np.zeros_like(tiles[0]))
  sheet=np.vstack([np.hstack(selected[i:i+4]) for i in range(0,len(selected),4)])
  cv2.imwrite(str(args.dataset/'review'/f'contact_{start//20:03d}.jpg'),sheet)
 print(args.dataset/'review')
if __name__=='__main__':main()
