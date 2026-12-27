"""1202 cmd_vel and legacy TCP drive message encoding."""
import json

def remoteControl(ws2, x_vel, W_theta, theta_vel):
    """写入float值到TABLE"""
    payload = {
    "packet": {
        "cmd": "region",
        "region": "cmd_vel",
        "index": 1
    },
    "msg": {
        "xvel": x_vel,
        "wheelTheta": W_theta,
        "thetavel": theta_vel,
       "isRemote":True
    }
    }
    ws2.send(json.dumps(payload))

def remote_control_tcp(ws, x_vel=0.0, y_vel=0.0, theta_vel=0.0):
    """按 TCP 协议手动遥控接口发送速度（x/y:m/s，t:rad/s）。"""
    ws.send(json.dumps({
        "cmd": "remoteControl",
        "x": float(x_vel),
        "y": float(y_vel),
        "t": float(theta_vel),
    }, separators=(",", ":")))
