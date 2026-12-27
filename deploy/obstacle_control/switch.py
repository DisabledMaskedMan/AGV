#!/usr/bin/python3
"""Idle-only service switch/rollback; never sends controller commands."""
import argparse
import fcntl
import json
from pathlib import Path
import shutil
import subprocess
import urllib.request

ROOT=Path(__file__).resolve().parents[2]
BACKUP=ROOT/'backups/obstacle_api_20261112'


def get(url):
    with urllib.request.urlopen(url,timeout=3) as response: return json.load(response)


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('operation',choices=('apply','rollback'))
    args=parser.parse_args()
    state_dir=Path.home()/'.local/state/second_box_dynamic'
    state_dir.mkdir(parents=True,exist_ok=True)
    with (state_dir/'test.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        state=get('http://127.0.0.1:8777/state?compact=1')
        flow=get('http://127.0.0.1:8090/api/global-safety').get('obstacle_control',{})
        if (state.get('armed') or state.get('test_active') or state.get('test_session_id') or
                state.get('manual_hold') or state.get('soft_stop') is not False or
                state.get('emergency') is not False or flow.get('active')):
            raise SystemExit('检测/任务仍活动或底盘状态不明确；退出测试并停稳后再切换')
        import websocket
        ws=websocket.create_connection('ws://192.168.31.7:6060',timeout=2)
        try:
            ws.send(json.dumps({'cmd':'getAgvStatus'}))
            while True:
                value=json.loads(ws.recv())
                if value.get('cmd')=='agvStatus_result': break
            data=value['data']; speed=data.get('agvSpeed',{})
            if data.get('movement')!=0 or any(type(speed.get(k)) not in (int,float) or not abs(speed[k])<=.005 for k in ('x','t')):
                raise SystemExit('车辆尚未停稳，不切换')
        finally: ws.close()
        if args.operation=='rollback':
            files=('src/mid360_dashboard/mid360_dashboard/server.py',
                   'src/mid360_dashboard/mid360_dashboard/static/app.js',
                   'src/agv_base_driver/agv_base_driver/global_obstacle_guard.py',
                   'scripts/test_second_box_dynamic.sh',
                   'src/mid360_dashboard/package.xml','src/agv_base_driver/package.xml')
            for path in files: shutil.copy2(BACKUP/path,ROOT/path)
            subprocess.run(['/bin/bash','-c','source /opt/ros/jazzy/setup.bash && source install/setup.bash && /usr/bin/colcon build --base-paths src --packages-select agv_base_driver mid360_dashboard --symlink-install'],cwd=ROOT,check=True)
        subprocess.run(['sudo','-n','systemctl','restart','global-obstacle-guard.service','mid360-live-workbench.service'],check=True)
        print(args.operation+' completed; no route/motion/release commands sent')


if __name__=='__main__': main()
