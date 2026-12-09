#!/usr/bin/env python3
"""Single final cmd_vel publisher; all upstream sources must use cmd_vel_requested."""
import json
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from nav2_msgs.msg import SpeedLimit
from social_safety import Safety


class Guard(Node):
    def __init__(self):
        super().__init__('social_safety')
        for k,v in [('warning_distance',1.5),('stop_distance',.8),('clear_hold',1.),('sensor_timeout',1.),('manual_mapping_lidar_only',False),('lidar_only_operation',False),('lidar_stop_distance',.3),('lidar_max_linear',.08),('lidar_max_angular',.3)]:self.declare_parameter(k,v)
        self.guard=Safety(*[self.get_parameter(k).value for k in ['warning_distance','stop_distance','clear_hold','sensor_timeout']])
        self.manual_mapping_lidar_only=self.get_parameter('manual_mapping_lidar_only').value
        self.lidar_only_operation=self.get_parameter('lidar_only_operation').value
        self.lidar_stop_distance=self.get_parameter('lidar_stop_distance').value
        self.lidar_max_linear=self.get_parameter('lidar_max_linear').value
        self.lidar_max_angular=self.get_parameter('lidar_max_angular').value
        if not (.30<=self.lidar_stop_distance<=.5 and 0<self.lidar_max_linear<=.1 and 0<self.lidar_max_angular<=.35):
            raise ValueError('Invalid LiDAR safety limits')
        self.command=Twist();self.command_at=self.scan_at=self.people_at=-1e9
        self.mode='navigation';self.mapping_session=False
        self.nearest_obstacle=self.nearest_person=float('inf');self.last_state=None;self.last_status_at=0.
        self.user_speed_limit=.26
        self.output=self.create_publisher(Twist,'cmd_vel',10)
        self.status=self.create_publisher(String,'/hri/safety',10)
        self.create_subscription(Twist,'cmd_vel_requested',lambda m:self.velocity(m,'nav'),10)
        self.create_subscription(Twist,'cmd_vel_manual',lambda m:self.velocity(m,'manual'),10)
        self.create_subscription(String,'/mapping/mode',self.mapping_mode,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String,'/hri/catalog',self.catalog,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(LaserScan,'scan',self.scan,qos_profile_sensor_data)
        self.create_subscription(String,'/perception/people',self.people,10)
        self.create_subscription(SpeedLimit,'speed_limit',self.set_speed_limit,10)
        self.create_timer(.05,self.tick)

    def mapping_mode(self,m):
        if m.data!=self.mode:
            self.command=Twist();self.command_at=-1e9
            self.guard.blocked=True;self.guard.clear_since=None
        self.mode=m.data

    def catalog(self,m):
        try:active=json.loads(m.data)['mapping_session'] is True
        except (ValueError,KeyError,TypeError):active=False
        if active!=self.mapping_session:
            self.command=Twist();self.command_at=-1e9
            self.guard.blocked=True;self.guard.clear_since=None
        self.mapping_session=active

    def velocity(self,m,source):
        if self.mode=='manual' and source!='manual':return
        if self.mode in ('auto','navigation') and source!='nav':return
        if self.mode=='stop':return
        if all(math.isfinite(x) for x in (m.linear.x,m.linear.y,m.angular.z)):
            self.command=m;self.command_at=time.monotonic()

    def scan(self,m):
        age=(self.get_clock().now()-rclpy.time.Time.from_msg(m.header.stamp)).nanoseconds/1e9
        if not 0<=age<=self.guard.timeout:return
        # Conservative all-round footprint protection works for forward/backward/rotation.
        ranges=[r for r in m.ranges if math.isfinite(r) and m.range_min<=r<=m.range_max]
        if ranges:
            self.nearest_obstacle=min(ranges);self.scan_at=time.monotonic()

    def people(self,m):
        try:
            data=json.loads(m.data)
            # Publisher heartbeat represents a completed observation, not absence of messages.
            if not data.get('valid') or data.get('frame_id')!='base_link':
                self.people_at=-1e9
                return
            people=data['people'];distances=[float(p['distance']) for p in people if p.get('distance') is not None]
            if any(not math.isfinite(d) or d<0 for d in distances):return
            self.nearest_person=min(distances,default=float('inf'));self.people_at=time.monotonic()
        except (ValueError,KeyError,TypeError):pass

    def set_speed_limit(self,m):
        value=float(m.speed_limit)
        if not math.isfinite(value) or value<0:return
        if value==0:self.user_speed_limit=.26
        elif m.percentage:
            if value<=100:self.user_speed_limit=min(.26,.26*value/100.)
        else:self.user_speed_limit=min(.26,value)

    def tick(self):
        now=time.monotonic()
        lidar_only=(self.lidar_only_operation and self.mode in ('manual','auto','navigation')) or (self.manual_mapping_lidar_only and self.mapping_session and self.mode=='manual')
        scale,state=self.guard.evaluate(now,now-self.scan_at,now-self.people_at,self.nearest_person,self.nearest_obstacle,now-self.command_at,require_people=not lidar_only,obstacle_stop=self.lidar_stop_distance if lidar_only else None)
        max_v,max_w=(self.lidar_max_linear,self.lidar_max_angular) if lidar_only else (.26,1.)
        max_v=min(max_v,getattr(self,'user_speed_limit',.26))
        m=Twist();m.linear.x=max(-max_v,min(max_v,self.command.linear.x))*scale
        m.angular.z=max(-max_w,min(max_w,self.command.angular.z))*scale
        self.output.publish(m)
        if state!=self.last_state or now-self.last_status_at>=1.:
            self.status.publish(String(data=json.dumps(dict(state=state,scale=scale,manual_lidar_only=lidar_only,lidar_only=lidar_only,nearest_obstacle_m=self.nearest_obstacle if math.isfinite(self.nearest_obstacle) else None,scan_age_s=max(0.,now-self.scan_at),nearest_person_m=self.nearest_person if math.isfinite(self.nearest_person) else None))))
            self.last_state=state
            self.last_status_at=now


def main():
    rclpy.init();n=Guard()
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:
        if rclpy.ok():n.output.publish(Twist())
        n.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
