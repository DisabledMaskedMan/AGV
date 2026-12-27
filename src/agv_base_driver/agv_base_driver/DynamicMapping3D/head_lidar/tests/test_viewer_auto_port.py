import pytest
from DynamicMapping3D.head_lidar import dashboard_server as viewer


def test_matching_existing_port_is_reused(monkeypatch,tmp_path):
    calls=[]
    def start(root,port):calls.append(port);return 'http://127.0.0.1:%d/' % port
    monkeypatch.setattr(viewer,'ensure_viewer',start)
    assert viewer.ensure_viewer_available(tmp_path,8774)=='http://127.0.0.1:8774/'
    assert calls==[8774]


def test_occupied_ports_are_skipped_without_touching_other_services(monkeypatch,tmp_path):
    calls=[]
    def start(root,port):
        calls.append(port)
        if port in (8774,8775):raise viewer.ViewerPortInUse('occupied')
        return 'http://127.0.0.1:%d/' % port
    monkeypatch.setattr(viewer,'ensure_viewer',start)
    assert viewer.ensure_viewer_available(tmp_path,8774)=='http://127.0.0.1:8776/'
    assert calls==[8774,8775,8776]


def test_other_start_failures_do_not_trigger_port_retry(monkeypatch,tmp_path):
    calls=[]
    def start(root,port):calls.append(port);raise RuntimeError('startup failure')
    monkeypatch.setattr(viewer,'ensure_viewer',start)
    with pytest.raises(RuntimeError,match='startup failure'):viewer.ensure_viewer_available(tmp_path,8774)
    assert calls==[8774]
