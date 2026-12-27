"""In-process, fail-closed manual recovery. Never clears interlocks."""
from .recovery_gate import validate_recovery, RecoveryBlocked
from . import terminal

class RecoveryCancelled(KeyboardInterrupt):
    pass

class ExternalPickupCancelled(RecoveryCancelled):
    """The six-box program was only waiting; do not stop the outside task."""


def await_confirmation(reason, snapshot, read_current, *, allow_restart=False,
                       restart_pose=None, ask=None, report=print):
    if ask is None:
        ask = input
    # snapshot must have been captured before the fault, while identity was valid.
    if not snapshot or not snapshot.get("map") or (not terminal.active() and snapshot.get("pause_pose") is None):
        raise RecoveryBlocked("No trustworthy pre-fault map and paused pose")
    if allow_restart and restart_pose is None:
        raise RecoveryBlocked("restart requires verified original point 2")
    report("\u6682\u505c: " + str(reason))
    while True:
        prompt = ("\u56de\u8f66=\u7ee7\u7eed, " +
                  ("2=\u91cd\u8d70\u8fdb\u5e93, " if allow_restart else "") +
                  "q=\u9000\u51fa: ")
        answer = ask(prompt).strip().lower()
        if answer == "q":
            raise RecoveryCancelled("operator cancelled")
        if answer not in ("", "1", "2") or (answer == "2" and not allow_restart):
            report("\u9009\u62e9\u65e0\u6548\uff0c\u4ecd\u5728\u6682\u505c")
            continue
        try:
            status, route, pose = read_current()
            validate_recovery(status, route, pose, snapshot["map"],
                              restart_pose if answer == "2" else snapshot["pause_pose"])
        except Exception as exc:
            report("\u65e0\u6cd5\u7ee7\u7eed: " + str(exc))
            continue
        return "restart" if answer == "2" else "continue"
