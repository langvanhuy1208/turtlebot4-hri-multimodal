"""Edit saved-map destinations without a robot or synthetic localization."""
import math
from lab_catalog import LabCatalog,gesture_slots,write_yaml
from semantic_map import normalize


def add_place(catalog_file,name,x,y,yaw=0.):
    name=name.strip();rid=normalize(name).replace(' ','_')
    if not rid:raise ValueError('Nhập tên địa điểm trước khi lưu.')
    catalog=LabCatalog(catalog_file)
    if normalize(name) in catalog.aliases or rid in catalog.regions:
        raise ValueError('Tên địa điểm đã tồn tại; hãy chọn tên khác.')
    catalog.validate_pose(x,y,yaw)
    data=catalog.data
    data['regions'].append(dict(id=rid,name=name,aliases=[],goal=dict(x=float(x),y=float(y),yaw=float(yaw))))
    data['gesture_destinations']=gesture_slots([r['id'] for r in data['regions']],data.get('gesture_destinations',[]))
    write_yaml(catalog.path,data)
    return LabCatalog(catalog.path)


def delete_place(catalog_file,rid):
    catalog=LabCatalog(catalog_file)
    if rid not in catalog.regions:raise ValueError('Địa điểm đã bị xóa hoặc không tồn tại.')
    data=catalog.data
    data['regions']=[r for r in data['regions'] if r['id']!=rid]
    data['gesture_destinations']=gesture_slots([r['id'] for r in data['regions']],data.get('gesture_destinations',[]))
    write_yaml(catalog.path,data)
    return LabCatalog(catalog.path)


def pixel_to_pose(catalog,u,v,yaw_degrees=0.):
    if not (0<=u<catalog.map.width and 0<=v<catalog.map.height):raise ValueError('Điểm nằm ngoài bản đồ.')
    if not math.isfinite(yaw_degrees):raise ValueError('Hướng phải là số hữu hạn.')
    x,y=catalog.map.pixel_to_world(u,v);yaw=math.radians(yaw_degrees)
    catalog.validate_pose(x,y,yaw)
    return x,y,yaw
