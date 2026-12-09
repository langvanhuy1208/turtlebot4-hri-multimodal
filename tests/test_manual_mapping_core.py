from pathlib import Path
import sys

import pytest
from nav_msgs.msg import OccupancyGrid

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from lab_catalog import LabCatalog
from manual_mapping_core import movement_state,save_named_map,save_pending_places
from session_storage import context,latest


def test_movement_requires_fresh_sensors_no_dock_and_clear_lidar():
    assert movement_state(.1,.1,.1,False,1.)=='Sẵn sàng điều khiển'
    assert movement_state(1.1,.1,.1,False,1.)!='Sẵn sàng điều khiển'
    assert movement_state(.1,1.1,.1,False,1.)!='Sẵn sàng điều khiển'
    assert movement_state(.1,.1,1.1,False,1.)!='Sẵn sàng điều khiển'
    assert movement_state(.1,.1,.1,True,1.)!='Sẵn sàng điều khiển'
    assert movement_state(.1,.1,.1,None,1.)!='Sẵn sàng điều khiển'
    assert movement_state(.1,.1,.1,False,.34)!='Sẵn sàng điều khiển'
    assert movement_state(.1,.1,.1,False,.38)=='Sẵn sàng điều khiển'
    assert movement_state(.1,.1,.1,False,float('inf'))!='Sẵn sàng điều khiển'


def test_explicit_save_creates_named_map_and_catalog_without_overwrite(tmp_path):
    m=OccupancyGrid();m.header.frame_id='map';m.info.width=30;m.info.height=30
    m.info.resolution=.05;m.info.origin.orientation.w=1.;m.data=[0]*900
    assert not (tmp_path/'maps').exists()
    first=save_named_map(tmp_path,m,'Phòng lab','')
    second=save_named_map(tmp_path,m,'Phòng lab','')
    assert first!=second and first.exists() and second.exists()
    assert LabCatalog(first).regions=={}
    assert latest(tmp_path,context('robot','', ''))==second
    assert not list((tmp_path/'maps/user_saved').glob('.pending_*'))


def test_reject_empty_name_or_missing_map(tmp_path):
    with pytest.raises(ValueError):save_named_map(tmp_path,None,'Phòng lab','')
    with pytest.raises(ValueError):save_named_map(tmp_path,None,'','')
    assert not (tmp_path/'maps').exists()


def test_places_can_be_saved_during_scan_then_committed_with_map(tmp_path):
    places=[dict(id='ban_1',name='Bàn 1',x=.75,y=.75,yaw=0.)]
    pending=save_pending_places(tmp_path,'abc123','',places)
    assert pending.exists()
    assert not (tmp_path/'maps/user_saved').exists()
    m=OccupancyGrid();m.header.frame_id='map';m.info.width=50;m.info.height=50
    m.info.resolution=.05;m.info.origin.orientation.w=1.;m.data=[0]*2500
    catalog=save_named_map(tmp_path,m,'Lab','',places)
    assert LabCatalog(catalog).regions['ban_1']['name']=='Bàn 1'


def test_invalid_place_does_not_create_named_map(tmp_path):
    m=OccupancyGrid();m.header.frame_id='map';m.info.width=30;m.info.height=30
    m.info.resolution=.05;m.info.origin.orientation.w=1.;m.data=[0]*900
    with pytest.raises(ValueError,match='Địa điểm'):
        save_named_map(tmp_path,m,'Lab','',[dict(id='outside',name='Xa',x=99,y=99,yaw=0.)])
    assert not list((tmp_path/'maps/user_saved').glob('lab_*'))
