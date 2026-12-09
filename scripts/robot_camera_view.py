#!/usr/bin/env python3
"""Show robot RGB and the latest perception result on the operator's laptop."""
import json
import time
import cv2
import numpy as np
from cv_bridge import CvBridge
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String


class RobotView(Node):
    def __init__(self):
        super().__init__('robot_camera_view')
        self.declare_parameter('image_topic','oakd/rgb/preview/image_raw')
        self.bridge=CvBridge();self.frame=None;self.people=None;self.observed=0.
        self.create_subscription(Image,self.get_parameter('image_topic').value,self.image,qos_profile_sensor_data)
        self.create_subscription(String,'/perception/people',self.perception,10)
        self.create_timer(.1,self.display)

    def image(self,msg):
        try:self.frame=self.bridge.imgmsg_to_cv2(msg,'bgr8')
        except Exception as error:self.get_logger().warning('Camera image: '+str(error))

    def perception(self,msg):
        try:self.people=json.loads(msg.data);self.observed=time.monotonic()
        except (ValueError,TypeError):self.people=None

    def display(self):
        if self.frame is None:
            frame=np.zeros((240,480,3),dtype=np.uint8)
            cv2.putText(frame,'Waiting for robot camera...', (12,120),cv2.FONT_HERSHEY_SIMPLEX,.65,(0,220,255),2)
            cv2.imshow('TurtleBot 4 - Robot camera',frame);cv2.waitKey(1)
            return
        frame=self.frame.copy();data=self.people
        fresh=isinstance(data,dict) and time.monotonic()-self.observed<1.5
        valid=fresh and data.get('valid') is True
        people=data.get('people',[]) if fresh else []
        if valid and data.get('source')=='gazebo_ground_truth':
            people=[p for p in people if p.get('distance',float('inf'))<=5.]
        label=(f'Nearby simulated people: {len(people)}' if data.get('source')=='gazebo_ground_truth'
               else f'People in camera: {len(people)}') if fresh and (valid or data.get('person_detected')) else 'People: unavailable'
        if fresh and not valid and data.get('person_detected'):label+=' | distance unavailable'
        if valid and any(p.get('distance') is None for p in people):label+=' | some distances unavailable'
        for person in people:
            bbox=person.get('bbox');distance=person.get('distance')
            if bbox and len(bbox)==4:
                x1,y1,x2,y2=(int(n) for n in bbox)
                cv2.rectangle(frame,(x1,y1),(x2,y2),(0,220,0),2)
                text=f'{distance:.2f} m' if isinstance(distance,(int,float)) else 'distance unavailable'
                cv2.putText(frame,text,(x1,max(20,y1-6)),cv2.FONT_HERSHEY_SIMPLEX,.6,(0,220,0),2)
        distances=[p['distance'] for p in people if isinstance(p.get('distance'),(int,float))]
        if distances:label+=f' | nearest: {min(distances):.2f} m'
        if valid and data.get('source')=='gazebo_ground_truth':label+=' | simulation ground truth'
        cv2.putText(frame,label,(10,25),cv2.FONT_HERSHEY_SIMPLEX,.55,(0,240,255),2)
        cv2.imshow('TurtleBot 4 - Robot camera',frame);cv2.waitKey(1)


def main():
    rclpy.init();node=RobotView()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        cv2.destroyAllWindows();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
