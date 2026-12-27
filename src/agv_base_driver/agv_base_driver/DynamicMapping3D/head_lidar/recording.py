"""Bounded asynchronous append-only recorder. Failure is a motion interlock."""
import json
import math
from pathlib import Path
import queue
import re
import threading
import time


def json_safe(value):
    if isinstance(value,float) and not math.isfinite(value):
        return 'NaN' if math.isnan(value) else 'Infinity' if value>0 else '-Infinity'
    if isinstance(value,dict): return {str(k):json_safe(v) for k,v in value.items()}
    if isinstance(value,(list,tuple)): return [json_safe(v) for v in value]
    if hasattr(value,'item'): return json_safe(value.item())
    return value


_JSON_SPECIAL=re.compile(r'"(?:[^"\\]|\\.)*"|-?Infinity|NaN')


def safe_dumps(value):
    # The C encoder handles finite point arrays directly. Replace only bare
    # nonfinite JSON tokens; complete quoted strings are matched and preserved.
    raw=json.dumps(value,ensure_ascii=False,allow_nan=True,separators=(',',':'),
                   default=lambda obj:obj.item())
    if 'NaN' not in raw and 'Infinity' not in raw: return raw
    return _JSON_SPECIAL.sub(lambda m:m[0] if m[0].startswith('"') else '"'+m[0]+'"',raw)


def compact_observation(row):
    if (row.get('kind')!='observation' or not row.get('points')
            or row.get('point_encoding')=='indices_into_points'): return row
    points=row['points'];lookup={tuple(p):i for i,p in enumerate(points)}
    diag=dict(row.get('side_diagnostics') or {})
    for key in ('fit_points','left_points','right_points'):
        if key in diag:
            diag[key.replace('_points','_indices')]=[lookup[tuple(p)] for p in diag.pop(key)]
    candidates={}
    for side,items in diag.get('candidates',{}).items():
        candidates[side]=[]
        for candidate in items:
            item=dict(candidate);item['point_indices']=[lookup[tuple(p)] for p in item.pop('points')]
            candidates[side].append(item)
    diag['candidates']=candidates
    if 'selected' in diag:
        selected={}
        for side,line in diag['selected'].items():
            item=dict(line);item['point_indices']=[lookup[tuple(p)] for p in item.pop('points')]
            selected[side]=item
        diag['selected']=selected
    front=dict(row.get('front_diagnostics') or {})
    for key in ('points','inliers','candidate_inliers','excluded_points'):
        # Legacy front coordinates can use a different reference origin.
        # Index only exact subsets; retain legacy arrays verbatim.
        if key in front and all(tuple(p) in lookup for p in front[key]):
            front[key+'_indices']=[lookup[tuple(p)] for p in front.pop(key)]
    return {**row,'side_diagnostics':diag,'front_diagnostics':front,'point_encoding':'indices_into_points'}


def expand_observation(row):
    if row is None or row.get('point_encoding')!='indices_into_points': return row
    # This runs in the viewer process only, reconstructing saved point identity.
    points=row['points'];diag=dict(row['side_diagnostics'])
    for key in ('fit_indices','left_indices','right_indices'):
        if key in diag: diag[key.replace('_indices','_points')]=[points[i] for i in diag.pop(key)]
    diag['candidates']={side:[{**{k:v for k,v in item.items() if k!='point_indices'},'points':[points[i] for i in item['point_indices']]} for item in items]
                        for side,items in diag.get('candidates',{}).items()}
    if 'selected' in diag:
        diag['selected']={side:{**{k:v for k,v in item.items() if k!='point_indices'},'points':[points[i] for i in item['point_indices']]}
                          for side,item in diag['selected'].items()}
    front=dict(row.get('front_diagnostics') or {})
    for key in ('points','inliers','candidate_inliers','excluded_points'):
        if key+'_indices' in front:
            front[key]=[points[i] for i in front.pop(key+'_indices')]
    return {**row,'side_diagnostics':diag,'front_diagnostics':front}


class RunRecorder:
    def __init__(self,directory,config,settings,*,capacity=512,clock=time.monotonic,opener=None):
        self.directory=Path(directory);self.directory.mkdir(parents=True,exist_ok=True)
        self.clock=clock;self.error=None;self.closed=False
        self.queue=queue.Queue(maxsize=capacity);self._lock=threading.Lock()
        self._opener=opener or (lambda p:p.open('a',encoding='utf-8'))
        self.manifest={'format':'head_lidar_motion.v1','created_unix_s':time.time(),
                       'config':config,'motion_settings':settings,'status':'running',
                       'timestamps':'t=host monotonic; received_unix_s=host UTC; source_header=unsynchronized sensor time',
                       'sources':{'head':'continuous selected ROS scan; raw frame id shared with observations/commands',
                                  'startup':'legacy getLaser scan_capture, separate source and frame identity'}}
        self._save_manifest()
        self.thread=threading.Thread(target=self._write,name='head-log-writer',daemon=True);self.thread.start()
        self.put('event',event='run_started')

    def _save_manifest(self):
        temp=self.directory/'manifest.tmp';temp.write_text(json.dumps(json_safe(self.manifest),ensure_ascii=False,indent=2),encoding='utf-8')
        temp.replace(self.directory/'manifest.json')

    def _fail(self,reason):
        with self._lock:
            if self.error is None: self.error=str(reason)

    def check(self):
        if self.error: raise RuntimeError('必要记录失败，停车退出：'+self.error)

    def put(self,kind,**data):
        if self.closed:
            self._fail('recorder already closed');return False
        if self.error: return False
        # No serialization, file access, blocking wait or browser interaction here.
        row={'kind':kind,'t':self.clock(),**data}
        try: self.queue.put_nowait(row);return True
        except queue.Full:
            self._fail('bounded log queue overflow');return False

    def _write(self):
        handle=None
        try:
            handle=self._opener(self.directory/'timeline.jsonl')
            while True:
                row=self.queue.get()
                try:
                    if row is None: break
                    handle.write(safe_dumps(compact_observation(row))+'\n')
                    handle.flush()  # Worker only; complete rows survive interruption.
                finally: self.queue.task_done()
        except BaseException as exc:
            self._fail(type(exc).__name__+': '+str(exc))
        finally:
            if handle is not None:
                try: handle.close()
                except Exception as exc: self._fail(exc)

    def close(self,status):
        if self.closed: return
        # Producers must be joined before this call. Drain every accepted row.
        while self.thread.is_alive():
            try: self.queue.put(None,timeout=.05);break
            except queue.Full: continue
        self.thread.join()
        self.closed=True
        self.manifest.update(status='recording_failed' if self.error else status,
                             recording_error=self.error,finished_unix_s=time.time())
        try: self._save_manifest()
        except Exception as exc: self._fail(exc)


def _process_writer(directory,rows,errors):
    """Own JSON encoding/GIL in a separate process; never imports hardware."""
    import signal
    # The parent handles terminal Ctrl+C, stops producers, then sends the
    # queue sentinel. A process-group SIGINT must not interrupt the flush.
    signal.signal(signal.SIGINT,signal.SIG_IGN)
    try:
        with (Path(directory)/'timeline.jsonl').open('a',encoding='utf-8') as handle:
            while True:
                row=rows.get()
                if row is None: break
                handle.write(safe_dumps(compact_observation(row))+'\n')
                handle.flush()
    except BaseException as exc:
        errors.send(type(exc).__name__+': '+str(exc))
    finally: errors.close()


class ProcessRunRecorder(RunRecorder):
    """Production writer isolates CPU-heavy JSON work from control/capture."""
    def __init__(self,directory,config,settings,*,capacity=512,clock=time.monotonic):
        import multiprocessing
        self.directory=Path(directory);self.directory.mkdir(parents=True,exist_ok=True)
        self.clock=clock;self._error=None;self.closed=False;self._closing=False
        self._lock=threading.Lock()
        context=multiprocessing.get_context('spawn')
        self.queue=context.Queue(maxsize=capacity)
        self._errors,child_errors=context.Pipe(duplex=False)
        self.manifest={'format':'head_lidar_motion.v1','created_unix_s':time.time(),
            'config':config,'motion_settings':settings,'status':'running','writer':'separate_process',
            'timestamps':'t=host monotonic; received_unix_s=host UTC; source_header=unsynchronized sensor time',
            'sources':{'head':'continuous selected ROS scan','startup':'separate legacy getLaser capture'}}
        self._save_manifest()
        self.thread=context.Process(target=_process_writer,args=(str(self.directory),self.queue,child_errors),
                                    name='head-log-writer',daemon=True)
        self.thread.start();child_errors.close();self.put('event',event='run_started')

    @property
    def error(self):
        if self._error is None and not self.closed and hasattr(self,'_errors'):
            try:
                if self._errors.poll(): self._error=self._errors.recv()
            except EOFError: pass
            if not self._closing and hasattr(self,'thread') and self.thread.exitcode is not None:
                self._error=self._error or 'log writer exited unexpectedly: '+str(self.thread.exitcode)
        return self._error

    @error.setter
    def error(self,value): self._error=value

    def close(self,status):
        if self.closed:return
        self._closing=True
        while self.thread.is_alive():
            try:self.queue.put(None,timeout=.05);break
            except queue.Full:continue
        self.thread.join()
        if self.thread.exitcode: self._fail('log writer exit code '+str(self.thread.exitcode))
        final_error=self.error
        self.closed=True
        self.manifest.update(status='recording_failed' if final_error else status,
                             recording_error=final_error,finished_unix_s=time.time())
        try:self._save_manifest()
        except Exception as exc:self._fail(exc)
        self.queue.close()
        if self.error:self.queue.cancel_join_thread()
        else:self.queue.join_thread()
        self._errors.close()
