#!/usr/bin/env python3
"""Launch manual SLAM, RViz, a LiDAR guard and an explicit-save panel."""
import argparse
import fcntl
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import rclpy

ROOT=Path(__file__).resolve().parents[1]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--namespace',default=os.environ.get('TB4_NS',''))
    args=parser.parse_args();ns=args.namespace.strip('/')
    if os.environ.get('ROS_DOMAIN_ID')=='98':raise SystemExit('Domain 98 dành cho mô phỏng; hãy cấu hình DDS robot thật.')
    prefix='/'+ns if ns else ''
    lock_path=Path(tempfile.gettempdir())/('tb4_manual_mapping_'+str(os.getuid())+'_'+(ns.replace('/','_') or 'root')+'.lock')
    lock=lock_path.open('w')
    try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:raise SystemExit('Đã có phiên quét tay cho robot này.')
    rclpy.init();check=rclpy.create_node('manual_mapping_preflight',namespace=prefix)
    for _ in range(20):rclpy.spin_once(check,timeout_sec=.1)
    publishers=check.get_publishers_info_by_topic(prefix+'/cmd_vel')
    conflicts=[name for name,nspace in check.get_node_names_and_namespaces()
               if nspace.rstrip('/')==prefix and name in ('slam_toolbox','social_safety','controller_server','bt_navigator','manual_mapping_panel')]
    check.destroy_node();rclpy.shutdown()
    if publishers or conflicts:
        raise SystemExit('Đã thấy nguồn cmd_vel hoặc SLAM/Nav2/phiên cũ; dừng các phiên đó trước khi quét: '+', '.join(conflicts))
    logdir=Path(tempfile.mkdtemp(prefix='tb4_manual_mapping_'))
    print('Log phiên:',logdir,flush=True)
    children=[];logs=[]
    def start(label,cmd):
        f=(logdir/(label+'.log')).open('a');logs.append(f)
        proc=subprocess.Popen(cmd,cwd=ROOT,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
        children.append((label,proc));return proc
    def stop_all():
        for label,proc in reversed(children):
            if proc.poll() is None:
                try:os.killpg(proc.pid,signal.SIGINT)
                except ProcessLookupError:pass
        for label,proc in reversed(children):
            try:proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                try:os.killpg(proc.pid,signal.SIGTERM)
                except ProcessLookupError:pass
                proc.wait(timeout=5)
        for f in logs:f.close()
    def quit_session(signum,frame):raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,quit_session)
    try:
        slam_cmd=['ros2','launch','turtlebot4_navigation','slam.launch.py','use_sim_time:=false','sync:=false','params:='+str(ROOT/'config/slam.yaml')]
        if ns:slam_cmd.append('namespace:='+ns)
        slam=start('slam',slam_cmd)
        remaps=[]
        if ns:
            for topic in ('mapping/mode','hri/safety','perception/people'):
                remaps.extend(['-r','/'+topic+':='+prefix+'/'+topic])
        guard=start('safety',['/usr/bin/python3',str(ROOT/'scripts/safety_node.py'),'--ros-args','-r','__ns:='+ (prefix or '/'),'-p','lidar_only_operation:=true','-p','lidar_stop_distance:=0.35','-p','lidar_max_linear:=0.10','-p','lidar_max_angular:=0.35',*remaps])
        rviz_cmd=['rviz2','-d',str(ROOT/'config/manual_mapping.rviz'),'--ros-args','-p','use_sim_time:=false']
        if ns:
            for topic in ('map','scan','robot_description','tf','tf_static'):
                rviz_cmd.extend(['-r','/'+topic+':='+prefix+'/'+topic])
        rviz=start('rviz',rviz_cmd)
        panel=start('panel',['/usr/bin/python3',str(ROOT/'scripts/manual_mapping_panel.py'),'--namespace',ns])
        print('Mở RViz và bảng quét tay. Bản đồ chỉ được lưu khi bấm LƯU MAP.',flush=True)
        while panel.poll() is None:
            for label,proc in [('slam',slam),('safety',guard),('rviz',rviz)]:
                if proc.poll() is not None:raise RuntimeError(label+' đã dừng; xem '+str(logdir/(label+'.log')))
            time.sleep(.2)
        if panel.returncode:raise RuntimeError('Bảng quét đã dừng bất thường; xem '+str(logdir/'panel.log'))
    except KeyboardInterrupt:pass
    finally:stop_all();lock.close()


if __name__=='__main__':main()
