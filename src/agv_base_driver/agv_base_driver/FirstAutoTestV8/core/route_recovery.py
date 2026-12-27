"""Conservative route recovery: never infer route progress from nearest node."""
from .recovery_gate import RecoveryBlocked
from .manual_recovery import await_confirmation

def recover_route(reason, snapshot, read_current, *, restart_pose=None,
                  restart_route=None, saved_identity=None, resume_route=None,
                  ask=None, report=print):
    """Continue a verified retained controller task, or explicitly restart at 2."""
    from .recovery_gate import validate_recovery, require_controller_idle
    from .manual_recovery import RecoveryCancelled
    if ask is None:
        ask = input
    allow_restart = restart_pose is not None and restart_route is not None
    report('\u8def\u7ebf\u6682\u505c: '+str(reason))
    while True:
        prompt = '回车继续 / q 结束' + (' / 2 重走进库' if allow_restart else '')
        choice = ask(prompt+': ').strip().lower()
        if choice=='q':
            raise RecoveryCancelled('operator cancelled')
        if choice not in ('','1','2') or (choice=='2' and not allow_restart):
            report('\u9009\u62e9\u65e0\u6548\uff0c\u4fdd\u6301\u6682\u505c')
            continue
        try:
            status,state,pose,control=read_current()
            if choice=='2':
                require_controller_idle(control)
                validate_recovery(status,state,pose,snapshot['map'],restart_pose)
            else:
                # Reuse status, map and stationary-pose checks; route identity below
                # separately proves the non-idle route is the same controller task.
                validate_recovery(status,0,pose,snapshot['map'],snapshot['pause_pose'])
                if type(state) is not int or state <= 0:
                    raise RecoveryBlocked('retained route not active')
                if resume_route is None or not matches_identity(saved_identity,control):
                    raise RecoveryBlocked('original route identity cannot be verified')
        except Exception as exc:
            report('\u65e0\u6cd5\u6062\u590d: '+str(exc))
            continue
        try:
            return restart_route() if choice=='2' else resume_route()
        except RecoveryCancelled:
            raise
        except Exception as exc:
            reason=exc
            report('\u6062\u590d\u672a\u5b8c\u6210: '+str(exc))


def capture_identity(control, expected_count):
    """Use documented path ID, run counter and node index only when all are valid."""
    if not isinstance(control, dict):
        return None
    path=control.get('pathid'); run=control.get('result_index')
    size=control.get('currentpathsize'); index=control.get('currentnodeindex')
    if any(type(v) is not int for v in (path,run,size,index,expected_count)):
        return None
    if path < 0 or run < 0 or size != expected_count or not 0 <= index < size:
        return None
    if control.get('result') != 0 or control.get('nav_model') not in ('TRACKING','AUTOMOVE'):
        return None
    return {'pathid':path,'run':run,'size':size,'index':index}

def matches_identity(saved,control):
    current=capture_identity(control, saved['size']) if saved else None
    return bool(current and current['pathid']==saved['pathid'] and current['run']==saved['run']
                and current['index']>=saved['index'])
