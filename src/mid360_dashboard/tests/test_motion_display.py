import json
import time

from mid360_dashboard.server import attach_motion_display


def test_motion_display_is_bound_to_live_session_and_instance(tmp_path):
    p=tmp_path/'motion.json'
    state=dict(test_active=True,test_session_id='run',instance_id='guard',test_data={})
    value=dict(session_id='run',guard_instance='guard',motion=dict(
        received=time.monotonic(),mode='shadow',estimated_remaining=.4))
    p.write_text(json.dumps(value));attach_motion_display(state,p)
    assert state['test_data']['motion']['mode']=='shadow'
    for overrides in ({'session_id':'old'}, {'guard_instance':'old'},
                      {'motion':dict(received=time.monotonic()-1)},
                      {'motion':dict(received=time.monotonic()+1)}):
        p.write_text(json.dumps(value | overrides));state['test_data']={}
        attach_motion_display(state,p);assert 'motion' not in state['test_data']
    state['test_active']=False;p.write_text(json.dumps(value))
    attach_motion_display(state,p);assert 'motion' not in state['test_data']
