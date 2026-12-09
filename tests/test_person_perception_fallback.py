import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
from rclpy.time import Time
from rclpy.clock import ClockType

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from person_perception import People


def test_camera_detection_is_reported_when_lidar_range_unavailable():
    stamp=Time(nanoseconds=1_000_000_000,clock_type=ClockType.ROS_TIME)
    box=SimpleNamespace(xyxy=[np.array([10.,20.,80.,120.])],conf=[.9])
    class Model:
        def predict(self,*args,**kwargs):return [SimpleNamespace(boxes=[box])]
    class Publisher:
        message=None
        def publish(self,message):self.message=json.loads(message.data)
    publisher=Publisher()
    node=SimpleNamespace(rgb=SimpleNamespace(header=SimpleNamespace(stamp=stamp.to_msg())),info=None,scan=None,
        get_clock=lambda:SimpleNamespace(now=lambda:stamp),get_parameter=lambda _:SimpleNamespace(value=.55),
        model=Model(),bridge=SimpleNamespace(imgmsg_to_cv2=lambda *_:np.zeros((4,4,3),dtype=np.uint8)),pub=publisher)
    People.tick(node)
    assert publisher.message['person_detected'] is True
    assert publisher.message['valid'] is False
    assert publisher.message['people'][0]['distance'] is None
    assert publisher.message['people'][0]['bbox']==[10.,20.,80.,120.]


def test_person_without_matching_lidar_is_valid_when_sensors_are_fresh():
    stamp=Time(nanoseconds=1_000_000_000,clock_type=ClockType.ROS_TIME)
    header=SimpleNamespace(stamp=stamp.to_msg(),frame_id='sensor')
    box=SimpleNamespace(xyxy=[np.array([10.,20.,80.,120.])],conf=[.9])
    rotation=SimpleNamespace(x=0.,y=0.,z=0.,w=1.)
    translation=SimpleNamespace(x=0.,y=0.,z=0.)
    tf=SimpleNamespace(transform=SimpleNamespace(rotation=rotation,translation=translation))
    class Model:
        def predict(self,*args,**kwargs):return [SimpleNamespace(boxes=[box])]
    class Publisher:
        message=None
        def publish(self,message):self.message=json.loads(message.data)
    publisher=Publisher()
    scan=SimpleNamespace(header=header,ranges=[1.,1.,1.],angle_min=2.5,angle_increment=.1,range_min=.05,range_max=10.)
    node=SimpleNamespace(rgb=SimpleNamespace(header=header,width=320,height=240),
        info=SimpleNamespace(width=320,height=240,k=[300.,0.,160.,0.,300.,120.,0.,0.,1.]),scan=scan,
        tf=SimpleNamespace(lookup_transform=lambda *_:tf),get_clock=lambda:SimpleNamespace(now=lambda:stamp),
        get_parameter=lambda _:SimpleNamespace(value=.55),model=Model(),
        bridge=SimpleNamespace(imgmsg_to_cv2=lambda *_:np.zeros((4,4,3),dtype=np.uint8)),pub=publisher)
    People.tick(node)
    assert publisher.message['valid'] is True
    assert publisher.message['person_detected'] is True
    assert publisher.message['people'][0]['distance'] is None
