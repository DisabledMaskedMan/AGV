"""Conservative in-process fork recovery, no repeated uncertain writes."""
import math
from .manual_recovery import await_confirmation
from .recovery_gate import RecoveryBlocked

def recover_fork(reason, snapshot, read_current, read_height, target, tolerance,
                 *, command_acknowledged, wait_for_target, ask=input, report=print):
    if not math.isfinite(float(target)) or not math.isfinite(float(tolerance)) or tolerance <= 0:
        raise RecoveryBlocked('invalid fork target')
    while True:
        await_confirmation(reason, snapshot, read_current, ask=ask, report=report)
        try:
            height=float(read_height())
            if not math.isfinite(height) or height < 0:
                raise ValueError('invalid height')
        except Exception as exc:
            report('\u53c9\u9ad8\u4e0d\u53ef\u7528: '+str(exc))
            continue
        report(f'放货恢复核对：实际叉高 {height:.3f} m，目标 {target:.3f} m')
        if abs(height-target)<=tolerance:
            return height
        if not command_acknowledged:
            report('\u8d27\u53c9\u547d\u4ee4\u56de\u6267\u4e0d\u660e\uff0c\u4fdd\u6301\u6682\u505c')
            continue
        try:
            return wait_for_target(target)
        except Exception as exc:
            reason=exc
