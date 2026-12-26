"""Detector adapters; no ROS, depth, or simulator truth inputs."""
import hashlib
import os
from pathlib import Path
import numpy as np


ALIASES = {'person': ['行人', '人'], 'chair': ['椅子'], 'dining table': ['餐桌', '桌子'],
           'couch': ['沙发'], 'bottle': ['瓶子'], 'cup': ['杯子'], 'book': ['书'],
           'laptop': ['笔记本电脑'], 'tv': ['电视'], 'potted plant': ['盆栽']}
ALIASES.update(fire=['火灾','火焰','火源'],goods=['散落商品','商品','纸箱','箱子'])
ALIASES.update(drum=['桶','散落桶','圆桶'],pallet=['托盘','托盘货物'],board=['木板','板材','掉落木板','斜靠板'])


def allowed_detection(detection, allowed_labels):
    """Admission policy only; raw detections remain available for evaluation."""
    return detection['label'] in allowed_labels


class YoloDetector:
    name = 'ultralytics_yolo11'
    score_type = 'model_confidence_not_calibrated_probability'

    def __init__(self, weights, device='cpu', confidence=.35, threads=2):
        path = Path(weights).expanduser().resolve()
        if not path.is_file() or path.suffix != '.pt':
            raise ValueError('YOLO requires an existing local .pt model_path; automatic download is disabled')
        if not 0 < confidence < 1:
            raise ValueError('confidence must be in (0,1)')
        try:
            os.environ.setdefault('YOLO_CONFIG_DIR', str(path.parent/'ultralytics_config'))
            import torch
            from ultralytics import YOLO, settings
        except ImportError as exc:
            raise RuntimeError('YOLO dependency missing; use the project .venv-vision Python') from exc
        torch.set_num_threads(threads)
        settings.update({'sync': False})
        self.sha256 = hashlib.sha256(path.read_bytes()).hexdigest()
        self.model = YOLO(str(path), task='detect')
        self.device, self.confidence = device, confidence
        self.detect(np.zeros((480, 640, 3), dtype=np.uint8))  # Warm up outside the observation TTL.

    def detect(self, bgr):
        result = self.model.predict(source=bgr, device=self.device, conf=self.confidence,
            imgsz=640, max_det=32, verbose=False, save=False)[0]
        detections = []
        for box, score, cls in zip(result.boxes.xyxy.cpu().numpy(), result.boxes.conf.cpu().numpy(),
                                   result.boxes.cls.cpu().numpy()):
            x1, y1, x2, y2 = map(float, box)
            height, width = bgr.shape[:2]
            x1, x2 = max(0., x1), min(float(width), x2)
            y1, y2 = max(0., y1), min(float(height), y2)
            if x2 > x1 and y2 > y1:
                detection=dict(label=result.names[int(cls)], class_id=int(cls), score=float(score),
                               bbox_xywh=[x1, y1, x2-x1, y2-y1])
                if detection['label']=='fire':detection['base_pixel']=[(x1+x2)/2,y2-1]
                detections.append(detection)
        return detections
