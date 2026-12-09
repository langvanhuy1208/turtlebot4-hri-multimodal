from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from lab_catalog import LabCatalog
from offline_places_core import add_place,delete_place,pixel_to_pose
from session_storage import write_grid


def sample(tmp_path):
    cells=np.zeros((60,60),dtype=np.int8);cells[:4,:]=100;cells[:,0:4]=100;cells[25:30,25:30]=-1
    write_grid(tmp_path,cells,.05,(-1.,-1.,0.))
    return tmp_path/'destinations.yaml'


def test_offline_saved_place_and_gesture_mapping_persist(tmp_path):
    file=sample(tmp_path);before=LabCatalog(file)
    x,y,yaw=pixel_to_pose(before,40,40,90)
    catalog=add_place(file,'Bàn số 1',x,y,yaw)
    assert catalog.regions['ban_so_1']['name']=='Bàn số 1'
    assert catalog.data['gesture_destinations']==['ban_so_1']
    assert LabCatalog(file).resolve('bàn số 1')=='ban_so_1'
    assert LabCatalog(file).regions['ban_so_1']['goal']['yaw']==pytest.approx(1.57079632679)


def test_invalid_point_duplicate_and_delete_are_safe(tmp_path):
    file=sample(tmp_path);catalog=LabCatalog(file)
    with pytest.raises(ValueError):pixel_to_pose(catalog,-1,0)
    with pytest.raises(ValueError):pixel_to_pose(catalog,1,1)
    x,y,yaw=pixel_to_pose(catalog,40,40)
    add_place(file,'Bàn 1',x,y,yaw)
    with pytest.raises(ValueError):add_place(file,'ban 1',x,y,yaw)
    result=delete_place(file,'ban_1')
    assert not result.regions
    assert LabCatalog(file).map.fingerprint()==catalog.map.fingerprint()


def test_gesture_assignment_kept_for_existing_places(tmp_path):
    file=sample(tmp_path);c=LabCatalog(file)
    for name,coords in [('A',(40,40)),('B',(45,40)),('C',(40,45))]:
        x,y,yaw=pixel_to_pose(c,*coords);c=add_place(file,name,x,y,yaw)
    assert c.data['gesture_destinations']==['a','b','c']
    assert delete_place(file,'b').data['gesture_destinations'][0]=='a'
