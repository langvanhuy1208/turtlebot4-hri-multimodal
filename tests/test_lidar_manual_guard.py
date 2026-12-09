import json
import sys
import time
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from geometry_msgs.msg import Twist
from nav2_msgs.msg import SpeedLimit
from safety_node import Guard
from social_safety import Safety


class Capture:
    def __init__(self): self.messages=[]
    def publish(self, message): self.messages.append(message)


def guard(mode, mapping_session):
    command=Twist();command.linear.x=.2;command.angular.z=.8
    now=time.monotonic()
    return SimpleNamespace(manual_mapping_lidar_only=True, lidar_only_operation=False, lidar_stop_distance=.5,lidar_max_linear=.08,lidar_max_angular=.3, mapping_session=mapping_session,
        mode=mode, guard=Safety(release=0), scan_at=now, people_at=now-100,
        command_at=now, nearest_person=float('inf'), nearest_obstacle=1.,
        command=command, output=Capture(), status=Capture(), last_state=None, last_status_at=0.)


def test_only_manual_mapping_can_use_lidar_and_speed_is_limited():
    g=guard('manual',True);Guard.tick(g)
    assert g.output.messages[-1].linear.x == .08
    assert g.output.messages[-1].angular.z == .3
    assert json.loads(g.status.messages[-1].data)['manual_lidar_only'] is True


def test_navigation_or_automatic_mapping_still_require_camera():
    for mode,mapping_session in [('navigation',False),('manual',False),('auto',True)]:
        g=guard(mode,mapping_session);Guard.tick(g)
        assert g.output.messages[-1].linear.x == 0.
        assert json.loads(g.status.messages[-1].data)['state'] == 'sensor_stale'


def test_mapping_lidar_only_stops_when_scan_stale():
    g=guard('manual',True);g.scan_at-=2;Guard.tick(g)
    assert g.output.messages[-1].linear.x == 0.
    assert json.loads(g.status.messages[-1].data)['state'] == 'sensor_stale'


def test_explicit_lidar_only_profile_allows_limited_navigation_but_stops_on_bad_scan():
    g=guard('navigation',False);g.lidar_only_operation=True;Guard.tick(g)
    assert g.output.messages[-1].linear.x == .08
    assert g.output.messages[-1].angular.z == .3
    g.scan_at-=2;Guard.tick(g)
    assert g.output.messages[-1].linear.x == 0.
    assert json.loads(g.status.messages[-1].data)['state'] == 'sensor_stale'


def test_explicit_lidar_only_profile_stops_auto_when_obstacle_is_close():
    g=guard('auto',True);g.lidar_only_operation=True;g.nearest_obstacle=.38;Guard.tick(g)
    assert g.output.messages[-1].linear.x == 0.
    assert json.loads(g.status.messages[-1].data)['state'] == 'obstacle_stop'


def test_invalid_camera_observation_expires_previous_person_data_immediately():
    g=guard('navigation',False);g.people_at=time.monotonic()
    Guard.people(g,SimpleNamespace(data=json.dumps({'valid':False,'frame_id':'base_link'})))
    Guard.tick(g)
    assert g.output.messages[-1].linear.x == 0.
    assert json.loads(g.status.messages[-1].data)['state'] == 'sensor_stale'


def test_unknown_person_range_does_not_force_stop_with_fresh_sensors():
    g=guard('navigation',False)
    Guard.people(g,SimpleNamespace(data=json.dumps({'valid':True,'frame_id':'base_link','people':[{'distance':None}]})))
    Guard.tick(g)
    assert g.output.messages[-1].linear.x > 0.
    assert json.loads(g.status.messages[-1].data)['state']=='clear'


def test_speed_limit_applies_to_navigation_and_keeps_lidar_cap():
    g=guard('navigation',False);g.people_at=time.monotonic()
    Guard.set_speed_limit(g,SpeedLimit(speed_limit=.05,percentage=False))
    Guard.tick(g)
    assert g.output.messages[-1].linear.x == .05
    Guard.set_speed_limit(g,SpeedLimit(speed_limit=.20,percentage=False))
    g.lidar_only_operation=True
    Guard.tick(g)
    assert g.output.messages[-1].linear.x == .08


def test_invalid_speed_limit_cannot_raise_output_limit():
    g=guard('navigation',False)
    Guard.set_speed_limit(g,SpeedLimit(speed_limit=.06,percentage=False))
    Guard.set_speed_limit(g,SpeedLimit(speed_limit=float('nan'),percentage=False))
    assert g.user_speed_limit==.06
    Guard.set_speed_limit(g,SpeedLimit(speed_limit=50.,percentage=True))
    assert g.user_speed_limit==.13


def test_manual_limits_allow_slower_close_drive_but_still_stop():
    g=guard('manual',True);g.lidar_only_operation=True
    g.lidar_stop_distance=.35;g.lidar_max_linear=.1;g.lidar_max_angular=.35
    g.nearest_obstacle=.38;Guard.tick(g)
    assert g.output.messages[-1].linear.x == .1
    assert g.output.messages[-1].angular.z == .35
    g.nearest_obstacle=.34;Guard.tick(g)
    assert g.output.messages[-1].linear.x == 0.
