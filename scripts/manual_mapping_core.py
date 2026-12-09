"""Small, testable pieces for the explicit-save manual mapping workflow."""
from datetime import datetime
import math
import os
from pathlib import Path
import tempfile
import uuid
import numpy as np
from semantic_map import normalize
import session_storage as storage
from lab_catalog import add_destination


def movement_state(scan_age, odom_age, dock_age, docked, nearest):
    if any(not math.isfinite(x) or x < 0 or x > 1.0 for x in (scan_age, odom_age, dock_age)):
        return 'Chờ LiDAR, odometry hoặc trạng thái dock mới'
    if docked is not False:
        return 'Robot đang trên dock hoặc chưa rõ trạng thái dock'
    if not math.isfinite(nearest):
        return 'LiDAR chưa có phép đo hợp lệ'
    if nearest < .35:
        return f'Dừng: vật gần nhất {nearest:.2f} m (tối thiểu 0,35 m)'
    return 'Sẵn sàng điều khiển'


def save_pending_places(root,session_id,namespace,places):
    if not session_id.isalnum():raise ValueError('Mã phiên không hợp lệ')
    file=Path(root)/'maps'/'pending_places'/(session_id+'.json')
    storage.atomic_json(file,dict(session_id=session_id,namespace=namespace,places=places,
        note='Tọa độ chỉ thuộc phiên SLAM này; cần lưu map cùng phiên trước khi dùng điều hướng.'))
    return file


def save_named_map(root, map_msg, map_name, namespace, places=()):
    name=normalize(map_name).replace(' ','_').strip('_')
    if not name:raise ValueError('Nhập tên bản đồ trước khi lưu')
    if map_msg is None or map_msg.header.frame_id.lstrip('/')!='map':raise ValueError('Chưa có bản đồ SLAM hợp lệ')
    grid=np.asarray(map_msg.data).reshape(map_msg.info.height,map_msg.info.width)
    o=map_msg.info.origin
    q=o.orientation
    yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    ctx=storage.context('robot','',namespace)
    parent=Path(root)/'maps'/'user_saved';parent.mkdir(parents=True,exist_ok=True)
    folder=parent/(name+'_'+datetime.now().strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:6])
    with tempfile.TemporaryDirectory(dir=parent,prefix='.pending_') as temporary:
        temporary=Path(temporary)
        storage.write_grid(temporary,grid,map_msg.info.resolution,(o.position.x,o.position.y,yaw))
        for place in places:
            try:add_destination(temporary/'destinations.yaml',place['id'],place['name'],[],place['x'],place['y'],place['yaw'])
            except (ValueError,KeyError) as e:raise ValueError(f"Địa điểm {place.get('name','?')} chưa hợp lệ trên map: {e}") from e
        storage.atomic_json(temporary/'map_metadata.json',dict(name=map_name,kind='named',context=ctx))
        os.replace(temporary,folder)
    catalog=folder/'destinations.yaml'
    storage.remember(root,catalog,ctx)
    return catalog
