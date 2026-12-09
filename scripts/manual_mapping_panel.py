#!/usr/bin/env python3
"""Manual mapping panel; velocity requests pass through the LiDAR safety guard."""
import argparse
import math
from pathlib import Path
import time
import tkinter as tk
from tkinter import ttk
import uuid

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
from geometry_msgs.msg import Twist
from irobot_create_msgs.msg import DockStatus
from nav_msgs.msg import OccupancyGrid,Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer,TransformListener
from manual_mapping_core import movement_state,save_named_map,save_pending_places
from semantic_map import normalize

ROOT=Path(__file__).resolve().parents[1]


class MappingPanelNode(Node):
    def __init__(self,namespace):
        prefix='/'+namespace.strip('/') if namespace.strip('/') else ''
        super().__init__('manual_mapping_panel',namespace=prefix,cli_args=['--ros-args','-r','/tf:='+prefix+'/tf','-r','/tf_static:='+prefix+'/tf_static'])
        self.tf=Buffer();self.listener=TransformListener(self.tf,self)
        self.scan_at=self.odom_at=self.dock_at=-1e9
        self.nearest=float('inf');self.docked=None;self.odom=None;self.map=None;self.map_at=-1e9
        self.pub=self.create_publisher(Twist,'cmd_vel_manual',10)
        self.mode=self.create_publisher(String,'mapping/mode',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(LaserScan,'scan',self.scan,qos_profile_sensor_data)
        self.create_subscription(Odometry,'odom',self.on_odom,qos_profile_sensor_data)
        self.create_subscription(DockStatus,'dock_status',self.on_dock,qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid,'map',self.on_map,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.mode.publish(String(data='manual'))

    def scan(self,m):
        age=(self.get_clock().now()-rclpy.time.Time.from_msg(m.header.stamp)).nanoseconds/1e9
        if not 0<=age<=1.:return
        points=[r for r in m.ranges if math.isfinite(r) and m.range_min<=r<=m.range_max]
        if points:self.nearest=min(points);self.scan_at=time.monotonic()

    def on_odom(self,m):
        age=(self.get_clock().now()-rclpy.time.Time.from_msg(m.header.stamp)).nanoseconds/1e9
        if 0<=age<=1.:self.odom=m;self.odom_at=time.monotonic()

    def on_dock(self,m):self.docked=m.is_docked;self.dock_at=time.monotonic()
    def on_map(self,m):self.map=m;self.map_at=time.monotonic()

    def status(self):
        now=time.monotonic()
        return movement_state(now-self.scan_at,now-self.odom_at,now-self.dock_at,self.docked,self.nearest)

    def stationary(self):
        if self.odom is None or time.monotonic()-self.odom_at>1:return False
        t=self.odom.twist.twist
        return abs(t.linear.x)<.02 and abs(t.linear.y)<.02 and abs(t.angular.z)<.05

    def current_place(self,display_name):
        if not self.stationary():raise ValueError('Robot chưa đứng yên hoặc odometry đã cũ')
        rid=normalize(display_name).replace(' ','_')
        if not rid:raise ValueError('Nhập tên địa điểm trước khi lưu')
        transform=self.tf.lookup_transform('map','base_link',rclpy.time.Time())
        age=(self.get_clock().now()-rclpy.time.Time.from_msg(transform.header.stamp)).nanoseconds/1e9
        if not 0<=age<=1.5:raise ValueError('Vị trí map → robot đã cũ')
        t=transform.transform;q=t.rotation
        return dict(id=rid,name=display_name,x=float(t.translation.x),y=float(t.translation.y),
                    yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))

    def send(self,v=0.,w=0.):
        if rclpy.ok():
            msg=Twist();msg.linear.x=v;msg.angular.z=w;self.pub.publish(msg)


def main():
    p=argparse.ArgumentParser();p.add_argument('--namespace',default='');args=p.parse_args()
    ns=args.namespace.strip('/')
    rclpy.init();node=MappingPanelNode(ns)
    root=tk.Tk();root.title('TurtleBot 4 — Quét và lưu map');root.geometry('820x'+str(min(740,root.winfo_screenheight()-60)))
    canvas=tk.Canvas(root,highlightthickness=0);scroll=ttk.Scrollbar(root,orient='vertical',command=canvas.yview)
    scroll.pack(side='right',fill='y');canvas.pack(side='left',fill='both',expand=True);canvas.configure(yscrollcommand=scroll.set)
    body=ttk.Frame(canvas);body_window=canvas.create_window((0,0),window=body,anchor='nw')
    body.bind('<Configure>',lambda e:canvas.configure(scrollregion=canvas.bbox('all')))
    canvas.bind('<Configure>',lambda e:canvas.itemconfigure(body_window,width=e.width))
    root.bind_all('<MouseWheel>',lambda e:canvas.yview_scroll(-int(e.delta/120),'units'))
    state=tk.StringVar(value='Đang chờ cảm biến...');info=tk.StringVar(value='Chưa lưu map nào')
    name=tk.StringVar(value='phong_lab');place_name=tk.StringVar();speed=tk.DoubleVar(value=.05);turn=tk.DoubleVar(value=.2)
    keys=set();pending={};closed=False;places=[];session_id=uuid.uuid4().hex
    ttk.Label(body,text='QUÉT MAP PHÒNG LAB',font=('',20,'bold')).pack(pady=12)
    ttk.Label(body,text='Giữ W/A/S/D hoặc các nút để điều khiển; thả ra để dừng.').pack()
    ttk.Label(body,textvariable=state,wraplength=670,font=('',12)).pack(pady=8)
    speed_row=ttk.Frame(body);speed_row.pack(fill='x',padx=40)
    ttk.Label(speed_row,text='Tốc độ tiến/lùi (m/s)').pack(side='left')
    tk.Scale(speed_row,variable=speed,from_=.02,to=.10,resolution=.01,orient='horizontal',length=170).pack(side='left')
    ttk.Label(speed_row,text='Tốc độ xoay (rad/s)').pack(side='left',padx=(20,0))
    tk.Scale(speed_row,variable=turn,from_=.1,to=.35,resolution=.05,orient='horizontal',length=150).pack(side='left')
    board=ttk.Frame(body);board.pack(pady=5)
    def stop():
        keys.clear()
        for timer in pending.values():root.after_cancel(timer)
        pending.clear();node.send()
    def press(key):
        if key in pending:root.after_cancel(pending.pop(key))
        if key in ('space','escape'):stop();return
        if key in ('w','a','s','d','up','left','down','right'):keys.add(key)
    def release(key):
        if key in pending:root.after_cancel(pending.pop(key))
        def done():pending.pop(key,None);keys.discard(key)
        pending[key]=root.after(25,done)
    for key,label,row,col in [('w','W / ↑\nTIẾN',0,1),('a','A / ←\nTRÁI',1,0),('s','S / ↓\nLÙI',1,1),('d','D / →\nPHẢI',1,2)]:
        button=tk.Button(board,text=label,width=12,height=2);button.grid(row=row,column=col,padx=4,pady=3)
        button.bind('<ButtonPress-1>',lambda e,k=key:press(k))
        button.bind('<ButtonRelease-1>',lambda e,k=key:release(k))
        button.bind('<Leave>',lambda e,k=key:keys.discard(k))
    tk.Button(body,text='DỪNG — SPACE',bg='#ac2222',fg='white',command=stop).pack(pady=5,ipadx=30)
    place_row=ttk.Frame(body);place_row.pack(pady=5)
    ttk.Label(place_row,text='Tên địa điểm:').pack(side='left')
    ttk.Entry(place_row,textvariable=place_name,width=25).pack(side='left',padx=7)
    def save_place():
        stop()
        try:
            place=node.current_place(place_name.get().strip())
            if any(p['id']==place['id'] for p in places):raise ValueError('Tên địa điểm đã tồn tại')
            updated=[*places,place]
            save_pending_places(ROOT,session_id,ns,updated)
            places.append(place);place_list.insert('end',place['name']);place_name.set('')
            info.set('Đã lưu địa điểm tạm. Bấm LƯU MAP để gắn các địa điểm vào bản đồ.')
        except Exception as e:info.set('Chưa lưu địa điểm: '+str(e))
    ttk.Button(place_row,text='LƯU ĐỊA ĐIỂM',command=save_place).pack(side='left')
    place_list=tk.Listbox(body,height=3,width=65);place_list.pack(pady=3)
    def remove_place():
        selected=place_list.curselection()
        if not selected:return
        index=selected[0];updated=places[:index]+places[index+1:]
        try:save_pending_places(ROOT,session_id,ns,updated)
        except Exception as e:info.set('Chưa xóa địa điểm: '+str(e));return
        places.pop(index);place_list.delete(index);info.set('Đã xóa địa điểm khỏi phiên quét.')
    ttk.Button(body,text='XÓA ĐỊA ĐIỂM ĐÃ CHỌN',command=remove_place).pack(pady=2)
    row=ttk.Frame(body);row.pack(pady=8)
    ttk.Label(row,text='Tên map:').pack(side='left')
    ttk.Entry(row,textvariable=name,width=28).pack(side='left',padx=7)
    def save():
        stop()
        try:
            if not node.stationary():raise ValueError('Robot chưa đứng yên hoặc odometry đã cũ')
            if time.monotonic()-node.map_at>5.:raise ValueError('Bản đồ chưa cập nhật; kiểm tra SLAM và LiDAR')
            path=save_named_map(ROOT,node.map,name.get().strip(),ns,places)
            info.set('Đã lưu: '+str(path.parent))
        except Exception as e:info.set('Chưa lưu map: '+str(e))
    ttk.Button(row,text='LƯU MAP',command=save).pack(side='left')
    ttk.Label(body,textvariable=info,wraplength=670).pack(pady=5)
    ttk.Label(body,text='Lưu địa điểm trong lúc quét; chỉ ghi map và gắn địa điểm khi bấm LƯU MAP.',wraplength=670).pack(pady=3)
    def key_down(e):
        if e.widget.winfo_class() not in ('Entry','TEntry','Text','Scale','TScale','Listbox'):press(e.keysym.lower())
    def key_up(e):release(e.keysym.lower())
    root.bind('<KeyPress>',key_down);root.bind('<KeyRelease>',key_up)
    def lost_focus(_):
        def check():
            if not closed and root.focus_displayof() is None:stop()
        root.after_idle(check)
    root.bind('<FocusOut>',lost_focus)
    def tick():
        if closed:return
        if not rclpy.ok():root.destroy();return
        for _ in range(8):rclpy.spin_once(node,timeout_sec=0)
        status=node.status();state.set(status)
        if status!='Sẵn sàng điều khiển':keys.clear()
        vx=speed.get()*(int(bool({'w','up'}&keys))-int(bool({'s','down'}&keys)))
        wz=turn.get()*(int(bool({'a','left'}&keys))-int(bool({'d','right'}&keys)))
        node.send(vx,wz);root.after(50,tick)
    def close():
        nonlocal closed
        stop();node.mode.publish(String(data='stop'));closed=True;root.destroy()
    root.protocol('WM_DELETE_WINDOW',close);root.after(100,tick);root.focus_force()
    try:root.mainloop()
    finally:
        if rclpy.ok():node.send();node.mode.publish(String(data='stop'))
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
