#!/usr/bin/env python3
"""Run a separate Gazebo/Nav2 simulation from a copy of the saved real map."""
import argparse
import fcntl
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import yaml
from saved_map_sim_core import prepare
from semantic_map import OccupancyMap
import session_storage as storage

ROOT=Path(__file__).resolve().parents[1]


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--catalog',type=Path)
    p.add_argument('--no-ui',action='store_true');p.add_argument('--no-rviz',action='store_true')
    args=p.parse_args()
    if os.environ.get('ROS_DOMAIN_ID')!='98' or os.environ.get('RMW_IMPLEMENTATION')!='rmw_cyclonedds_cpp':
        raise SystemExit('Cần domain mô phỏng 98 và CycloneDDS cục bộ; chạy scripts/start_saved_map_sim.sh.')
    source=args.catalog or storage.latest(ROOT,storage.context('robot','',''))
    if source is None:raise SystemExit('Không tìm thấy map robot đã lưu. Dùng --catalog để chỉ định.')
    shared=Path('/tmp')/f'tb4_cuoiky_runtime_{os.getuid()}'
    shared.mkdir(exist_ok=True);lock=(shared/'saved_map_sim.lock').open('w')
    try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:raise SystemExit('Phiên mô phỏng map đã chạy.')
    pidfile=shared/'runner.pid'
    if pidfile.exists():
        try:os.kill(int(pidfile.read_text()),0)
        except (ProcessLookupError,ValueError):pass
        else:raise SystemExit('Đang có phiên mô phỏng dự án. Hãy dừng phiên đó trước.')
    runtime=Path(tempfile.mkdtemp(prefix='tb4_saved_map_sim_'));folder=runtime/'map'
    pose,count=prepare(source,folder,ROOT/'worlds/lab_slam.sdf')
    os.environ['IGN_PARTITION']='tb4_cuoiky_saved_map_98'
    os.environ['ROS_LOG_DIR']=str(runtime/'ros');os.environ['HF_HOME']=str(ROOT/'.cache-voice/huggingface')
    os.environ.setdefault('TB4_AUTO_MIC','0');os.environ.setdefault('TB4_AUTO_CAMERA','0')
    for v in ('QT_QPA_PLATFORM_PLUGIN_PATH','QT_QPA_FONTDIR'):
        if 'cv2' in os.environ.get(v,''):os.environ.pop(v,None)
    os.environ['OMP_NUM_THREADS']='1';os.environ['OPENBLAS_NUM_THREADS']='1';os.environ['LP_NUM_THREADS']='2'
    pidfile.write_text(str(os.getpid()));(shared/'current_partition').write_text(os.environ['IGN_PARTITION']+'\n')
    logs=[];children={}
    def start(key,command,console=False):
        f=(runtime/(key+'.log')).open('a');logs.append(f)
        children[key]=subprocess.Popen(command,cwd=ROOT,stdout=None if console else f,stderr=subprocess.STDOUT,start_new_session=True)
        return children[key]
    def stop_all():
        for proc in reversed(list(children.values())):
            if proc.poll() is None:
                try:os.killpg(proc.pid,signal.SIGINT)
                except ProcessLookupError:pass
        for proc in reversed(list(children.values())):
            try:proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                try:os.killpg(proc.pid,signal.SIGTERM)
                except ProcessLookupError:pass
                try:proc.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    try:os.killpg(proc.pid,signal.SIGKILL)
                    except ProcessLookupError:pass
                    proc.wait()
        for f in logs:f.close()
        if pidfile.exists() and pidfile.read_text().strip()==str(os.getpid()):pidfile.unlink()
        lock.close()
    signal.signal(signal.SIGTERM,lambda *_:(_ for _ in ()).throw(KeyboardInterrupt()))
    try:
        print(f'Đang mở bản sao mô phỏng của {source}; tường dựng từ map: {count}.',flush=True)
        world=start('world',['ros2','launch',str(ROOT/'launch/saved_map_world.launch.py'),
            'world_file:='+str(folder/'world.sdf'),'x:='+str(pose['x']),'y:='+str(pose['y']),'yaw:='+str(pose['yaw'])])
        nav_config=yaml.safe_load((ROOT/'config/nav2.yaml').read_text())
        for key in ('local_costmap','global_costmap'):
            parameters=nav_config[key][key]['ros__parameters']
            parameters['robot_radius']=.40
            parameters['inflation_layer']['inflation_radius']=.70
        (runtime/'nav2_sim.yaml').write_text(yaml.safe_dump(nav_config,sort_keys=False))
        nav=start('navigation',['ros2','launch','tb4_cuoiky','lab_navigation.launch.py',
            'catalog:='+str(folder/'destinations.yaml'),'use_sim_time:=true','start_rviz:=false',
            'nav_params:='+str(runtime/'nav2_sim.yaml'),'localization_params:='+str(ROOT/'config/localization.yaml')])
        if not args.no_rviz:
            cfg=yaml.safe_load((ROOT/'config/nav_maze.rviz').read_text());m=OccupancyMap(folder/'map.yaml')
            cfg['Visualization Manager']['Views']['Current'].update(X=m.origin[0]+m.width*m.resolution/2,
                Y=m.origin[1]+m.height*m.resolution/2,Scale=min(90.,800/max(1.,m.width*m.resolution),650/max(1.,m.height*m.resolution)))
            (runtime/'view.rviz').write_text(yaml.safe_dump(cfg,allow_unicode=True,sort_keys=False))
            start('rviz',['rviz2','-d',str(runtime/'view.rviz'),'--ros-args','-p','use_sim_time:=true'])
        ready=start('ready',['/usr/bin/python3',str(ROOT/'scripts/lab_sim_ready.py'),'--folder',str(folder)])
        deadline=time.monotonic()+150
        while ready.poll() is None:
            if world.poll() is not None or nav.poll() is not None:raise RuntimeError('Gazebo hoặc Navigation dừng; xem log trong '+str(runtime))
            if time.monotonic()>deadline:raise TimeoutError('Định vị mô phỏng chưa sẵn sàng; xem log trong '+str(runtime))
            time.sleep(.2)
        if ready.returncode:raise RuntimeError('Không khởi tạo được định vị; xem '+str(runtime/'ready.log'))
        start('alerts',['/usr/bin/python3',str(ROOT/'scripts/safety_terminal.py')],console=True)
        if not args.no_ui:
            start('panel',['/usr/bin/python3',str(ROOT/'scripts/hri_panel.py')])
            start('robot_camera',['/usr/bin/python3',str(ROOT/'scripts/robot_camera_view.py')])
            camera=ROOT/'.venv-gesture/bin/python';model=ROOT/'models/gesture_recognizer.task'
            if camera.is_file() and model.is_file():start('gesture',[str(camera),str(ROOT/'scripts/gesture_recognition_node.py'),
                '--ros-args','-p','model_path:='+str(model),'-p','camera_index:=0','-p','hri_mode:=true'])
        print('SẴN SÀNG: RViz và Navigation dùng bản sao GD2. Robot thật không kết nối. Log:',runtime,flush=True)
        while True:
            for key in ('world','navigation'):
                if children[key].poll() is not None:raise RuntimeError(key+' đã dừng; xem log trong '+str(runtime))
            if 'panel' in children and children['panel'].poll() is not None:break
            time.sleep(.3)
    except KeyboardInterrupt:pass
    finally:stop_all()


if __name__=='__main__':main()
