"""Prepare an isolated Gazebo approximation and catalog from a saved map."""
import json
import math
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET
import cv2
import numpy as np
import yaml
from lab_catalog import LabCatalog
from semantic_map import OccupancyMap


def rectangles(mask):
    """Merge equal horizontal runs across rows; rectangle bounds are exclusive."""
    active={};out=[]
    for y,row in enumerate(np.asarray(mask,dtype=bool)):
        edges=np.flatnonzero(np.diff(np.r_[False,row,False]))
        next_active={}
        for left,right in zip(edges[::2],edges[1::2]):
            key=(int(left),int(right))
            if key in active:
                index=active[key];out[index][3]=y+1
            else:
                index=len(out);out.append([key[0],y,key[1],y+1])
            next_active[key]=index
        active=next_active
    return out


def world_rectangles(occupancy,downsample=2):
    if downsample<1:raise ValueError('Invalid world resolution')
    m=occupancy;image=m.image.astype(float)/255.
    probability=image if m.meta.get('negate',0) else 1.-image
    occupied=probability>float(m.meta['occupied_thresh'])
    h,w=occupied.shape;ph=(-h)%downsample;pw=(-w)%downsample
    coarse=np.pad(occupied,((0,ph),(0,pw))).reshape((h+ph)//downsample,downsample,(w+pw)//downsample,downsample).any(axis=(1,3))
    ox,oy,yaw=m.origin;c=math.cos(yaw);s=math.sin(yaw);r=m.resolution
    for a,b,d,e in rectangles(coarse):
        left=a*downsample;right=min(d*downsample,w);top=b*downsample;bottom=min(e*downsample,h)
        lx=(left+right)*.5*r;ly=(h-(top+bottom)*.5)*r
        yield (ox+c*lx-s*ly,oy+s*lx+c*ly,(right-left)*r,(bottom-top)*r,yaw)


def spawn_pose(occupancy, goal):
    """Choose nearby clear space in the same component, leaving saved goals intact."""
    x, y, yaw = (float(goal[k]) for k in ('x', 'y', 'yaw'))
    m = occupancy
    u, v = m.world_to_pixel(x, y)
    if not (0 <= u < m.width and 0 <= v < m.height):
        raise ValueError('Vị trí bắt đầu nằm ngoài map.')
    if m.free[v, u] and m.clearance[v, u] >= .65:
        return dict(x=x, y=y, yaw=yaw)
    mask = (m.free & (m.clearance >= .35)).astype(np.uint8)
    _, labels = cv2.connectedComponents(mask, connectivity=8)
    component = labels[v, u]
    candidates = (labels == component) & (m.clearance >= .65) if component else np.zeros_like(mask, dtype=bool)
    rows, cols = np.nonzero(candidates)
    if len(rows):
        distances = (cols-u)**2 + (rows-v)**2
        i = int(np.argmin(distances))
        if math.sqrt(float(distances[i])) * m.resolution <= 1.:
            x, y = m.pixel_to_world(int(cols[i]), int(rows[i]))
    return dict(x=x, y=y, yaw=yaw)


def prepare(catalog_file,output,base_world):
    source=LabCatalog(catalog_file)
    if not source.regions:raise ValueError('Bản đồ chưa có địa điểm để mô phỏng.')
    if Path(source.map.meta['image']).name!=source.map.meta['image']:
        raise ValueError('Map mô phỏng yêu cầu ảnh trong cùng thư mục map.yaml.')
    out=Path(output);out.mkdir(parents=True,exist_ok=False)
    shutil.copy2(source.map.image_path,out/source.map.image_path.name)
    shutil.copy2(source.map.path,out/'map.yaml')
    data=dict(source.data);data['map']='map.yaml';data['map_sha256']=OccupancyMap(out/'map.yaml').fingerprint()
    (out/'destinations.yaml').write_text(yaml.safe_dump(data,allow_unicode=True,sort_keys=False))
    LabCatalog(out/'destinations.yaml')
    first=next(iter(source.regions.values()))['goal']
    pose=spawn_pose(source.map,first)
    (out/'initial_pose.json').write_text(json.dumps(pose)+'\n')
    tree=ET.parse(base_world);world=tree.getroot().find('world');world.set('name','saved_lab')
    for model in list(world.findall('model')):
        if model.get('name')=='person_1':
            model.find('pose').text='1000 1000 .85 0 0 0'
        elif model.get('name')!='ground_plane':world.remove(model)
    model=ET.SubElement(world,'model',{'name':'saved_map_walls'});ET.SubElement(model,'static').text='true'
    link=ET.SubElement(model,'link',{'name':'walls'})
    count=0
    for x,y,width,height,yaw in world_rectangles(source.map):
        for tag in ('collision','visual'):
            part=ET.SubElement(link,tag,{'name':f'{tag}_{count}'})
            ET.SubElement(part,'pose').text=f'{x:.6f} {y:.6f} 0.75 0 0 {yaw:.8f}'
            geometry=ET.SubElement(part,'geometry');box=ET.SubElement(geometry,'box')
            ET.SubElement(box,'size').text=f'{width:.6f} {height:.6f} 1.5'
            if tag=='visual':
                material=ET.SubElement(part,'material')
                ET.SubElement(material,'ambient').text='0.55 0.60 0.65 1'
                ET.SubElement(material,'diffuse').text='0.55 0.60 0.65 1'
        count+=1
    if not count:raise ValueError('Map không có tường để dựng mô phỏng.')
    tree.write(out/'world.sdf',encoding='utf-8',xml_declaration=True)
    return pose,count
