"""Image-only detector for this stylized factory's visual appearance.

This is a scene-specific color/shape baseline, not a general fire detector.
No object names, simulator poses, paths, or known fire locations are inputs.
"""
import cv2
import numpy as np


def overlap(a, b):
    x,y,w,h=a;u,v,s,t=b
    intersection=max(0,min(x+w,u+s)-max(x,u))*max(0,min(y+h,v+t)-max(y,v))
    return intersection/max(1,min(w*h,s*t))


class FactoryDetector:
    name = 'factory_rgbd_color_shape_v1'
    score_type = 'heuristic_color_shape_evidence_not_calibrated_probability'

    def detect(self, bgr):
        hsv=cv2.cvtColor(bgr,cv2.COLOR_BGR2HSV)
        hue,sat,value=cv2.split(hsv);height,width=bgr.shape[:2]
        warm=(hue<36)&(sat>100)&(value>110)
        navy=(hue>=90)&(hue<=130)&(sat>115)&(value<115)
        result=[]
        def contours(mask, close=3):
            image=(mask.astype(np.uint8)*255)
            image=cv2.morphologyEx(image,cv2.MORPH_CLOSE,np.ones((close,close),np.uint8))
            return cv2.findContours(image,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)[0]
        def box(x,y,w,h):
            x0,y0=max(0,int(x)),max(0,int(y));x1,y1=min(width,int(x+w)),min(height,int(y+h))
            return [float(x0),float(y0),float(x1-x0),float(y1-y0)]
        # Flames combine red outer lobes and yellow emissive cores. Pure
        # orange cargo, vests, warning poles and floor stripes do not suffice.
        for contour in contours(warm & (value>205)):
            x,y,w,h=cv2.boundingRect(contour);area=cv2.contourArea(contour)
            if area<90 or h<18 or w<8 or not .65<h/w<5.:continue
            patch=hsv[y:y+h,x:x+w];red=((patch[:,:,0]<8)&(patch[:,:,1]>120)&(patch[:,:,2]>210)).sum()
            yellow=((patch[:,:,0]>=12)&(patch[:,:,0]<40)&(patch[:,:,1]>100)&(patch[:,:,2]>225)).sum()
            if red<.03*w*h or yellow<.025*w*h:continue
            result.append(dict(label='fire',class_id=100,score=.9,bbox_xywh=box(x,y,w,h),
                               base_pixel=[float(x+w/2),float(y+h-1)]))
        # An orange work vest must have dark blue trouser evidence directly
        # underneath. This separates the worker model from orange cartons.
        orange=(hue>=8)&(hue<=29)&(sat>105)&(value>75)
        for contour in contours(orange,5):
            x,y,w,h=cv2.boundingRect(contour);area=cv2.contourArea(contour)
            if area<75 or h<9 or w<6 or not .3<w/h<2.5:continue
            x0,x1=max(0,x-int(.25*w)),min(width,x+int(1.25*w))
            y0,y1=min(height,y+h),min(height,y+int(3.1*h))
            if y1<=y0 or navy[y0:y1,x0:x1].sum()<max(15,.08*w*h):continue
            trousers=np.argwhere(navy[y0:y1,x0:x1])
            bottom=y0+int(trousers[:,0].max())+1
            bounds=box(x-.15*w,y-.3*h,1.3*w,bottom-y+.35*h)
            if bounds[0]<=1 or bounds[0]+bounds[2]>=width-1:continue
            if any(d['label']=='fire' and overlap(bounds,d['bbox_xywh'])>.3 for d in result):continue
            result.append(dict(label='person',class_id=0,score=.85,bbox_xywh=bounds,
                               depth_bbox_xywh=box(x+.2*w,y+.45*h,.6*w,.45*h)))
        # Brown and orange rectangular packaging. Exclude bright emissive
        # flames and the body/head of an already detected worker.
        package=(hue>=8)&(hue<32)&(sat>85)&(sat<235)&(value>45)&(value<230)
        # Thin floor paint can touch a box silhouette and connect it all the
        # way to the image border; remove those lines before finding objects.
        package=cv2.morphologyEx(package.astype(np.uint8),cv2.MORPH_OPEN,np.ones((3,3),np.uint8)).astype(bool)
        for contour in contours(package,3):
            x,y,w,h=cv2.boundingRect(contour);area=cv2.contourArea(contour)
            if area<100 or min(w,h)<10 or not .45<w/h<3.2 or area/(w*h)<.58:continue
            if x<=1 or x+w>=width-1:continue
            bounds=box(x,y,w,h)
            if any(overlap(bounds,d['bbox_xywh'])>.25 for d in result):continue
            result.append(dict(label='goods',class_id=101,score=.75,bbox_xywh=bounds))
        # Keep the strongest nonduplicate detections; repeated detections of
        # the same vest must not become several people.
        selected=[]
        for d in sorted(result,key=lambda d:(d['score'],d['bbox_xywh'][2]*d['bbox_xywh'][3]),reverse=True):
            if not any(d['label']==s['label'] and overlap(d['bbox_xywh'],s['bbox_xywh'])>.6 for s in selected):selected.append(d)
        return selected[:32]
