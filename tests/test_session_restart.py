from pathlib import Path
from types import SimpleNamespace
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from project_session import Session


class Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message.data)


def session():
    return SimpleNamespace(phase='mapping', scan_stopped=False, restart_mode=None,
                           control=Publisher(), publish=lambda *args: None)


def test_switch_modes_without_stopping_does_not_reset():
    s = session()
    Session.mapping_request(s, SimpleNamespace(data='auto'))
    assert s.control.messages == ['auto']
    assert s.restart_mode is None


def test_stop_then_manual_requests_new_map_before_manual_motion():
    s = session()
    Session.mapping_request(s, SimpleNamespace(data='stop'))
    Session.mapping_request(s, SimpleNamespace(data='manual'))
    assert s.restart_mode == 'manual'
    assert s.control.messages == ['stop', 'stop']


def test_stop_cancels_queued_auto_restart():
    s = session()
    Session.mapping_request(s, SimpleNamespace(data='stop'))
    Session.mapping_request(s, SimpleNamespace(data='auto'))
    Session.mapping_request(s, SimpleNamespace(data='stop'))
    assert s.restart_mode is None
    assert 'auto' not in s.control.messages


def test_restart_waits_for_fresh_stationary_odom():
    s = SimpleNamespace(phase='mapping', resetting_scan=False, restart_mode='auto',
                        saved=None, mode='stop', stationary=lambda: False)
    Session.maybe_restart_scan(s)
    assert s.restart_mode == 'auto'
    assert not s.resetting_scan
