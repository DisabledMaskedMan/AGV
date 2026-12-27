"""Loopback, read-only log viewer. No robot transports or motion imports."""
import argparse
import bisect
import errno
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
import json
from pathlib import Path
import socket
import subprocess
import sys
import threading
import time
from urllib.error import URLError
from urllib.parse import parse_qs,urlparse
from urllib.request import urlopen

IDENTITY='head-lidar-log-viewer.v1'
STATIC=Path(__file__).parent/'dashboard'
from .recording import json_safe,expand_observation


class LogIndex:
    """Index complete JSONL rows incrementally; retain offsets, not point arrays."""
    def __init__(self,directory):
        self.directory=directory;self.offset=0;self.rows=[];self.by_kind={};self.scans={};self.observations={}
        self.phase_events=[];self.warning=None;self.lock=threading.Lock()

    def manifest(self):
        try:
            result=json.loads((self.directory/'manifest.json').read_text())
            if (self.directory.name.startswith('motion_test_') and result.get('status')=='running'
                    and Path('/proc').is_dir() and not motion_process_active()):
                result['status']='interrupted'
            return result
        except (OSError,ValueError): return {'status':'legacy','config':{},'warning':'旧日志没有原始点云，无法完整回放'}

    def update(self):
        path=self.directory/'timeline.jsonl';self.warning=None
        if not path.exists(): self.warning='旧日志没有原始点云，无法完整回放';return
        with path.open('rb') as f:
            f.seek(self.offset)
            while True:
                position=f.tell();line=f.readline()
                if not line: break
                if not line.endswith(b'\n'):
                    self.warning='末尾残缺记录已忽略，完整行仍可回放';break
                self.offset=f.tell()
                try: row=json.loads(line)
                except ValueError:
                    self.warning='存在损坏的完整行，已跳过';continue
                kind=row.get('kind','unknown');i=len(self.rows)
                meta={'index':i,'t':row.get('t',0),'kind':kind,'frame_id':row.get('frame_id')}
                if kind=='command': meta['plot']={'speed':row['speed_m_s'],'steer':row['steering_rad']*180/3.141592653589793}
                if kind=='control':
                    side=row.get('side') or {};walls=row.get('walls') or {}
                    meta['plot']={'error':side.get('distance_error_m'),'yaw':side.get('yaw_error_rad',walls.get('left_yaw',0))*180/3.141592653589793}
                if kind=='event' and row.get('event')=='phase': self.phase_events.append(i)
                self.rows.append((position,meta));self.by_kind.setdefault(kind,[]).append(i)
                if kind=='scan': self.scans[row['frame_id']]=i
                if kind=='observation': self.observations[row['frame_id']]=i

    def read(self,index):
        with (self.directory/'timeline.jsonl').open('rb') as f:
            f.seek(self.rows[index][0]);return expand_observation(json.loads(f.readline()))

    def previous(self,kind,index):
        values=self.by_kind.get(kind,[]);p=bisect.bisect_right(values,index)
        return self.read(values[p-1]) if p else None

    def frame(self,index):
        index=max(0,min(index,len(self.rows)-1))
        selected=self.read(index);scan=self.previous('scan',index)
        # A control row explicitly selects the scan used, even if a newer raw
        # frame arrived while fitting was in progress.
        frame_id=selected.get('frame_id') if selected['kind'] in ('control','observation','command') else None
        if frame_id in self.scans and self.scans[frame_id]<=index: scan=self.read(self.scans[frame_id])
        obs_index=self.observations.get(scan['frame_id']) if scan else None
        observation=self.read(obs_index) if obs_index is not None and obs_index<=index else None
        previous=self.previous('observation',index)
        if observation is None and scan:
            # Raw frame not fitted: show its points; never reuse old geometry as current.
            from .scans import points_from_packet
            points=points_from_packet(scan['packet']).tolist()
        else: points=observation.get('points',[]) if observation else []
        phase_index=bisect.bisect_right(self.phase_events,index)
        phase=self.read(self.phase_events[phase_index-1]).get('phase') if phase_index else None
        return {'served_monotonic_s':time.monotonic(),'phase':phase,'index':index,'t':selected['t'],'selected_kind':selected['kind'],'scan':scan,
                'points':points,'observation':observation,'previous_observation':previous if observation is None else None,
                'control':self.previous('control',index),'command':self.previous('command',index),
                'event':self.previous('event',index),'manifest':self.manifest(),'warning':self.warning}


def motion_process_active(proc=None):
    """A controller process takes priority even before its manifest exists."""
    if proc is None:
        from DynamicMapping3D.locking import controller_lock_held
        from .config import DEFAULTS
        if controller_lock_held(DEFAULTS['websocket_url']):
            return True
    proc=Path('/proc') if proc is None else Path(proc)
    if not proc.is_dir(): return False
    for item in proc.glob('[0-9]*'):
        try:
            args=item.joinpath('cmdline').read_bytes().split(b'\0')
            stages=(b'motion-test',b'create-map',b'stationary-test')
            head = (b'DynamicMapping3D.head_lidar' in args or
                    (b'DynamicMapping3D.main' in args and
                     (b'head-lidar' in args or b'--profile=head-lidar' in args)))
            if (head and
                any((b'--stage' in args and stage in args) or b'--stage='+stage in args for stage in stages)):
                return True
        except OSError: continue
    return False


class LiveObserver:
    """Best-effort, latest-only and lazy; never controls a vehicle."""
    def __init__(self, active=motion_process_active, factory=None, clock=time.monotonic):
        self.active,self.factory,self.clock=active,factory,clock
        self.lock=threading.Lock(); self.wanted_until=0.0; self.packet=None
        self.points=[]; self.state='idle'; self.error=None; self.received_unix_s=None
        self.thread=None; self.stop_event=threading.Event(); self.suspended=False

    def request(self):
        with self.lock:
            if self.suspended and self.active():
                return {'state':'task_active','error':None,'packet':None,'points':[],'age_s':None}
            if self.suspended:
                self.suspended=False; self.stop_event=threading.Event()
            self.wanted_until=self.clock()+3.0
            if self.thread is None or not self.thread.is_alive():
                self.thread=threading.Thread(target=self._run,name='readonly-live-observer',daemon=True)
                self.thread.start()
            packet=self.packet; points=self.points; state=self.state; error=self.error; received=self.received_unix_s
        now=self.clock()
        age=None if packet is None else max(0.0,now-packet['scan_received_at'])
        if age is not None and age>2.0: state='stale'
        return {'state':state,'error':error,'packet':packet,'points':points,
                'age_s':age,'received_unix_s':received,'served_monotonic_s':now}

    def _run(self):
        # Linux applies nice to the calling thread; the subscriber's receive
        # thread inherits it. This work must yield to vehicle processes.
        if sys.platform.startswith('linux'):
            try:
                import os
                os.nice(10)
            except OSError:
                pass
        from .config import load
        from .scans import points_from_packet
        from .viewer_scan import subscribe_viewer
        cfg=load(); factory=self.factory or subscribe_viewer; subscriber=None; previous=None
        try:
            while not self.stop_event.is_set():
                with self.lock: wanted=self.clock()<self.wanted_until
                if not wanted: break
                if self.active():
                    if subscriber is not None:
                        subscriber.close(); subscriber=None
                    with self.lock:
                        self.packet=None; self.points=[]; self.state='task_active'; self.error=None
                    self.stop_event.wait(.15); continue
                try:
                    if subscriber is None:
                        subscriber=factory(cfg['websocket_url'],cfg['side_wall'],timeout=.75)
                    packet=subscriber.read_packet()
                    if self.active(): continue
                    if packet['frame_id'] != previous:
                        previous=packet['frame_id']
                        compact={k:v for k,v in packet.items() if k not in ('source_raw',)}
                        points=points_from_packet(packet).tolist()
                        with self.lock:
                            self.packet=compact;self.points=points;self.state='receiving';self.error=None;self.received_unix_s=time.time()
                    self.stop_event.wait(.1)
                except Exception as exc:
                    with self.lock: self.state='unavailable';self.error=str(exc);self.packet=None;self.points=[]
                    if subscriber is not None:
                        try: subscriber.close()
                        except Exception: pass
                    subscriber=None;previous=None;self.stop_event.wait(.5)
        finally:
            if subscriber is not None:
                try: subscriber.close()
                except Exception: pass
            with self.lock: self.packet=None;self.points=[];self.state='idle'

    def suspend(self):
        with self.lock:
            self.suspended=True; self.wanted_until=0; self.stop_event.set(); thread=self.thread
        if thread is not None: thread.join(timeout=2)
        if thread is not None and thread.is_alive(): raise RuntimeError('independent scan subscriber did not stop')
        with self.lock:
            self.packet=None; self.points=[]; self.state='task_active'

    def close(self):
        self.suspend()


class ViewerServer(ThreadingHTTPServer):
    daemon_threads=True
    def __init__(self,address,root):
        self.root=Path(root).resolve();self.indices={};self.index_lock=threading.Lock();self.observer=LiveObserver()
        super().__init__(address,Handler)

    def directory(self,name):
        path=(self.root/name).resolve()
        if path.parent!=self.root or not path.is_dir(): raise ValueError('unknown run')
        return path

    def index(self,name):
        with self.index_lock:
            if name not in self.indices: self.indices[name]=LogIndex(self.directory(name))
            return self.indices[name]


class Handler(BaseHTTPRequestHandler):
    def log_message(self,*a): pass
    def send_json(self,value,status=200):
        raw=json.dumps(json_safe(value),ensure_ascii=False,allow_nan=False).encode()
        self.send_response(status);self.send_header('Content-Type','application/json; charset=utf-8')
        self.send_header('Cache-Control','no-store');self.send_header('Content-Length',str(len(raw)));self.end_headers();self.wfile.write(raw)

    def do_POST(self):
        if urlparse(self.path).path != '/api/observe/suspend': return self.send_json({'error':'not found'},404)
        try:
            self.server.observer.suspend(); self.send_json({'suspended':True})
        except RuntimeError as exc: self.send_json({'error':str(exc)},503)

    def do_GET(self):
        parsed=urlparse(self.path);q=parse_qs(parsed.query)
        try:
            if parsed.path=='/api/identity':
                return self.send_json({'service':IDENTITY,'root':str(self.server.root),'read_only':True,
                                       'controller_lock_aware':True})
            if parsed.path=='/api/observe':
                return self.send_json(self.server.observer.request())
            if parsed.path=='/api/runs':
                runs=[]
                if self.server.root.exists():
                    for p in sorted(self.server.root.iterdir(),reverse=True):
                        if p.is_dir() and any((p/f).exists() for f in ('manifest.json','summary.json','timeline.jsonl')):
                            idx=LogIndex(p);m=idx.manifest()
                            runs.append({'id':p.name,'status':m.get('status'),'created_unix_s':m.get('created_unix_s')})
                runs.sort(key=lambda r:(r.get('created_unix_s') or 0,r['id']),reverse=True)
                return self.send_json(runs)
            if parsed.path in ('/api/timeline','/api/frame','/api/startup'):
                name=q.get('run',[''])[0];idx=self.server.index(name)
                with idx.lock:
                    idx.update()
                    if parsed.path=='/api/timeline':
                        after=max(0,int(q.get('after',['0'])[0]));limit=min(2000,max(1,int(q.get('limit',['1000'])[0])))
                        return self.send_json({'rows':[m for _,m in idx.rows[after:after+limit]],'total':len(idx.rows),
                            'manifest':idx.manifest(),'warning':idx.warning})
                    if parsed.path=='/api/frame':
                        if not idx.rows: return self.send_json({'manifest':idx.manifest(),'warning':idx.warning,'points':[]})
                        return self.send_json(idx.frame(int(q.get('index',[str(len(idx.rows)-1)])[0])))
                    startup=idx.directory/'startup.json'
                    if not startup.exists(): return self.send_json({'warning':'起点扫描尚未完成；持续头顶扫描见实时视图'})
                    data=json.loads(startup.read_text());capture=data.get('scan_capture_path')
                    result={'startup':data,'source':'legacy_startup_getLaser'}
                    if capture:
                        path=Path(capture).resolve()
                        if idx.directory not in path.parents: raise ValueError('startup capture outside run')
                        result['capture']=json.loads(path.read_text())
                    else: result['warning']='本记录无原起点扫描帧，不能完整回放该来源'
                    return self.send_json(result)
            routes={'/':'index.html','/app.js':'app.js','/style.css':'style.css'}
            if parsed.path not in routes: return self.send_json({'error':'not found'},404)
            file=STATIC/routes[parsed.path];raw=file.read_bytes()
            self.send_response(200);self.send_header('Content-Type',{'html':'text/html; charset=utf-8','js':'text/javascript; charset=utf-8','css':'text/css; charset=utf-8'}[file.suffix[1:]])
            self.send_header('Cache-Control','no-store');self.send_header('Content-Length',str(len(raw)));self.end_headers();self.wfile.write(raw)
        except (BrokenPipeError,ConnectionResetError): pass
        except (ValueError,OSError,KeyError) as exc: self.send_json({'error':str(exc)},400)


def suspend_observer(port):
    from urllib.request import Request
    request=Request('http://127.0.0.1:%d/api/observe/suspend' % port, data=b'', method='POST')
    with urlopen(request, timeout=3) as response:
        if json.load(response).get('suspended') is not True: raise RuntimeError('独立雷达观察未停止')


def suspend_active_viewers(proc=None):
    """Suspend every known local head viewer; reject obsolete non-lock-aware servers."""
    proc = Path('/proc') if proc is None else Path(proc)
    if not proc.is_dir():
        return
    ports = set()
    names = {'DynamicMapping3D.head_lidar.dashboard_server',
             'experiments.head_lidar_mapping.dashboard_server'}
    for item in proc.glob('[0-9]*'):
        try:
            args = [a.decode('utf-8') for a in item.joinpath('cmdline').read_bytes().split(b'\0') if a]
        except (OSError, UnicodeError):
            continue
        if not names.intersection(args):
            continue
        port = 8766
        for i, arg in enumerate(args):
            if arg == '--port' and i+1 < len(args): port = int(args[i+1])
            elif arg.startswith('--port='): port = int(arg.split('=',1)[1])
        if not 1 <= port <= 65535:
            raise RuntimeError('只读网页端口无效，不能确认雷达观察状态')
        ports.add(port)
    for port in ports:
        try:
            with urlopen('http://127.0.0.1:%d/api/identity' % port, timeout=2) as response:
                identity = json.load(response)
            if identity.get('service') != IDENTITY or identity.get('controller_lock_aware') is not True:
                raise RuntimeError('旧版只读网页不支持作业锁，请先重启该网页：%d' % port)
            suspend_observer(port)
        except (OSError, ValueError) as exc:
            raise RuntimeError('无法确认只读网页已释放雷达：%d' % port) from exc


class ViewerPortInUse(RuntimeError):
    """A local viewer port belongs to a different root or service."""


def ensure_viewer(root,port=8766):
    root=Path(root).resolve();root.mkdir(parents=True,exist_ok=True)
    url='http://127.0.0.1:%d'%port
    def existing():
        try:
            with urlopen(url+'/api/identity',timeout=.3) as r: identity=json.load(r)
            if identity.get('service')==IDENTITY and identity.get('root')==str(root): return True
        except (URLError,OSError,ValueError): pass
        return False
    if existing(): return url+'/'
    probe=socket.socket()
    probe.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
    try: probe.bind(('127.0.0.1',port))
    except OSError as exc:
        if exc.errno == errno.EADDRINUSE:
            raise ViewerPortInUse('网页端口 %d 被其他服务占用；用 --viewer-port 更换端口'%port) from exc
        raise
    finally: probe.close()
    log=(root/'viewer.log').open('ab')
    try:
        process=subprocess.Popen([sys.executable,'-B','-m','DynamicMapping3D.head_lidar.dashboard_server',
            '--log-dir',str(root),'--port',str(port)],cwd=Path(__file__).resolve().parents[2],
            stdin=subprocess.DEVNULL,stdout=log,stderr=log,start_new_session=True)
    finally: log.close()
    deadline=time.monotonic()+5
    while time.monotonic()<deadline:
        if existing(): return url+'/'
        if process.poll() is not None: break
        time.sleep(.05)
    raise RuntimeError('独立网页启动失败，查看 '+str(root/'viewer.log'))


def ensure_viewer_available(root, preferred_port=8766):
    """Reuse the matching viewer or find another port; never stop a service."""
    for port in range(preferred_port, min(65535, preferred_port + 100) + 1):
        try:
            return ensure_viewer(root, port)
        except ViewerPortInUse:
            continue
    for _ in range(5):
        with socket.socket() as probe:
            probe.bind(('127.0.0.1', 0))
            port = probe.getsockname()[1]
        try:
            return ensure_viewer(root, port)
        except ViewerPortInUse:
            continue
    raise RuntimeError('无法找到可用的只读网页端口')


def main(argv=None):
    from .config import DEFAULTS
    parser=argparse.ArgumentParser(description='只读头顶雷达实时/历史回放网页；不连接底盘')
    parser.add_argument('--log-dir',default=DEFAULTS['log_dir']);parser.add_argument('--port',type=int,default=8766)
    args=parser.parse_args(argv)
    try:
        try: server=ViewerServer(('127.0.0.1',args.port),args.log_dir)
        except OSError:
            with urlopen('http://127.0.0.1:%d/api/identity'%args.port,timeout=.3) as response:
                identity=json.load(response)
            if identity.get('service')==IDENTITY and identity.get('root')==str(Path(args.log_dir).resolve()):
                print('复用只读调试网页 http://127.0.0.1:%d/'%args.port);return 0
            raise OSError('其他服务占用端口')
        print('只读调试网页 http://127.0.0.1:%d/ 日志 %s'%(server.server_port,server.root),flush=True)
        server.serve_forever()
    except KeyboardInterrupt: pass
    except OSError as exc:
        print('网页端口被占用或启动失败：%s；请使用 --port 更换端口'%exc,file=sys.stderr);return 1
    return 0

if __name__=='__main__': raise SystemExit(main())
