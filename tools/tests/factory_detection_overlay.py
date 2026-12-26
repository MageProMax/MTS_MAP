#!/usr/bin/python3
"""Check that the camera overlay draws only detections on their own RGB frame."""
import importlib.util
import json
import time
from pathlib import Path
from PyQt5 import QtWidgets as W
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

ROOT = Path(__file__).resolve().parents[2]

def main():
    rclpy.init(); app=W.QApplication([])
    spec=importlib.util.spec_from_file_location('ui',ROOT/'src/rm_bnrobot_function/src/nav_client_ui.py')
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    node=Node('overlay_contract');ui=module.NavigationConsole(node);ui.camera_view.resize(400,300);ui.show()
    def image(sec):
        msg=Image();msg.header.stamp.sec=sec;msg.width=400;msg.height=300
        msg.encoding='rgb8';msg.step=1200;msg.data=bytes([30,30,30])*(400*300);return msg
    def result(sec,labels):
        return String(data=json.dumps(dict(status='ok',rgb_stamp=dict(sec=sec,nanosec=0),
            detections_2d=labels)))
    try:
        detection=[dict(label='person',score=.91,bbox_xywh=[70,80,100,120])]
        ui.receive_detection_image(image(10));ui.receive_detections(result(11,detection))
        assert ui.camera_view.image.isNull(), 'different timestamps must not match'
        ui.receive_detections(result(10,detection));app.processEvents()
        assert ui.camera_view.stamp==10 and ui.camera_view.detections==detection
        rendered=ui.camera_view.grab().toImage()
        green=sum(1 for y in range(rendered.height()) for x in range(rendered.width())
                  if (lambda c:c.green()>170 and c.red()<60 and c.blue()<150)(rendered.pixelColor(x,y)))
        assert green>50,green
        ui.receive_detection_image(image(11));assert ui.camera_view.stamp==11
        ui.receive_detection_image(image(9));ui.receive_detections(result(9,detection))
        assert ui.camera_view.stamp==11,'out-of-order results must not roll back the video'
        ui.receive_image(image(12));ui.last_detection_wall=time.monotonic()-2;ui.refresh_camera()
        assert ui.camera_view.stamp==12 and not ui.camera_view.detections,'raw fallback must clear boxes'
        print('PASS exact RGB timestamp matching, green boxes, reordered messages and raw fallback')
    finally:
        ui.close();node.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':main()
