"""Fail-closed predicates for manual six-box recovery; no vehicle commands."""
import math
from . import terminal

class RecoveryBlocked(RuntimeError):
    pass

def _number(value):
    if isinstance(value, bool):
        raise RecoveryBlocked("invalid position")
    try:
        result = float(value)
    except (TypeError, ValueError):
        raise RecoveryBlocked("invalid position")
    if not math.isfinite(result):
        raise RecoveryBlocked("invalid position")
    return result

def validate_recovery(status, route_state, pose, expected_map, paused_pose,
                      max_distance=0.05, max_yaw=math.radians(2)):
    if not isinstance(status, dict):
        raise RecoveryBlocked("status unavailable")
    for names in (("emgstop", "emgStop"), ("wheellock", "wheelLock"),
                  ("issoftpause", "isSoftPause")):
        present = [status[k] for k in names if k in status]
        if not present:
            raise RecoveryBlocked("missing interlock: " + names[0])
        if any(v not in (False, 0, "0") or v is None for v in present):
            raise RecoveryBlocked("active or invalid interlock: " + names[0])
    for k in ("collisionwarning", "collisionWarning"):
        if k in status and (status[k] is None or status[k] not in (False, 0, "0")):
            raise RecoveryBlocked("active or invalid interlock: " + k)
    if status.get("movement") not in (0, "0") or status.get("movement") is None:
        raise RecoveryBlocked("vehicle not confirmed stopped")
    if type(route_state) is not int or route_state != 0:
        raise RecoveryBlocked("route not confirmed idle")
    if type(status.get("statuCode")) is not int or status["statuCode"] not in (2, 6):
        raise RecoveryBlocked("localization invalid")
    if status.get("inbuildmap") not in (None, False, 0, "0"):
        raise RecoveryBlocked("controller is mapping")
    position = status.get("pos")
    if not isinstance(position, dict) or not expected_map or position.get("mapname") != expected_map:
        raise RecoveryBlocked("map mismatch")
    if "errorcode" not in status and "errcode" not in status:
        raise RecoveryBlocked("missing controller errors")
    if status.get("errorcode") is None and status.get("errcode") is None:
        raise RecoveryBlocked("controller errors unavailable")
    codes = set()
    def collect(value):
        if value is None:
            return
        if isinstance(value, (list, tuple)):
            for item in value: collect(item)
        elif type(value) is int or (isinstance(value, str) and value.isdecimal()):
            codes.add(int(value))
        else:
            raise RecoveryBlocked("invalid controller errors")
    collect(status.get("errorcode")); collect(status.get("errcode"))
    if codes - {0,60001,10032,20202,20215}:
        raise RecoveryBlocked("controller errors: " + repr(sorted(codes)))
    if terminal.active():
        return pose  # Formal six-box verifies task identity and stopping, not XY/yaw drift.
    if not isinstance(pose,(tuple,list)) or len(pose)!=3 or not isinstance(paused_pose,(tuple,list)) or len(paused_pose)!=3:
        raise RecoveryBlocked("pose unavailable")
    x,y,yaw=map(_number,pose); px,py,pyaw=map(_number,paused_pose)
    if math.hypot(x-px,y-py)>max_distance or abs(math.atan2(math.sin(yaw-pyaw),math.cos(yaw-pyaw)))>max_yaw:
        raise RecoveryBlocked("vehicle moved since pause")
    return (x,y,yaw)


def require_controller_idle(control):
    if not isinstance(control, dict):
        raise RecoveryBlocked("controller state unavailable")
    # 部分底盘固件的 getControlState 不上报 currentpathsize/nav_model/action_exist，
    # 仅在字段存在时校验，缺失时以已核验的 0x211==0 和 movement==0 为准。
    if "currentpathsize" in control and (type(control["currentpathsize"]) is not int or control["currentpathsize"] != 0):
        raise RecoveryBlocked("controller task not confirmed idle")
    if "nav_model" in control and control["nav_model"] not in (None, "FREE"):
        raise RecoveryBlocked("controller task not confirmed idle")
    if "action_exist" in control and control["action_exist"] not in (None, False):
        raise RecoveryBlocked("controller task not confirmed idle")
    if "c_action_exist" in control and control["c_action_exist"] not in (None, False):
        raise RecoveryBlocked("controller task not confirmed idle")
