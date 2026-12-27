import json
import pytest
from agv_base_driver.obstacle_control import ObstacleClient
from agv_base_driver.second_box_obstacle_test import parser


def test_cli_retains_external_dispatch_options():
    args=parser().parse_args(['--external-dispatch','--point18','1','2','3',
                              '--point20','4','5','6','--map-id','map'])
    assert args.external_dispatch and args.point20==[4,5,6]
    assert args.motion_compensation=='off'
    assert parser().parse_args(['--cleanup']).cleanup


@pytest.mark.parametrize('channels',[[],['bad'],'cargo',['cargo','cargo']])
def test_sdk_rejects_implicit_or_unknown_channels(channels):
    with pytest.raises(ValueError): ObstacleClient().open(channels=channels)


def test_compact_guard_snapshot_skips_diagnostic_deepcopy():
    from agv_base_driver.global_obstacle_guard import Coordinator
    class NeverCopy:
        def __deepcopy__(self,memo): raise AssertionError('compact path copied diagnostics')
    guard=Coordinator(object())
    guard.last_stop={'reason':'test','sources':{'3d':{'diagnostics':NeverCopy()}}}
    guard.test_first_stop=NeverCopy()
    state=guard.snapshot(compact=True)
    assert state['last_stop'] is None and state['test_first_stop'] is None
    assert set(state['detector_enabled'])=={'3d','suspended143','suspended110'}
    json.dumps(state)
