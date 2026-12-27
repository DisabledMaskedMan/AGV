"""Concise operator messages and independent, per-invocation protocol logs."""
import contextlib
import json
import os
import sys
import threading
import time
import traceback
import uuid
from datetime import datetime
from pathlib import Path


class Journal:
    def __init__(self, directory, *, verbose=False):
        from FirstAutoTestV8.recording import RunRecorder
        self.log_dir = Path(directory)
        self.log_dir.mkdir(parents=True,exist_ok=True)
        self.run_id = datetime.now().strftime("%Y%m%d_%H%M%S_") + uuid.uuid4().hex[:8]
        self.verbose = verbose
        self.console = sys.stdout
        self._lock = threading.RLock()
        self._detail = (self.log_dir / (self.run_id+".jsonl")).open("x",encoding="utf-8")
        self._legacy = RunRecorder(self.log_dir,run_id=self.run_id)
        self.latest = {"owner":"DynamicMapping3D","run_id":self.run_id,"result":"running",
                       "phase":"starting","current_issue":None,"detail_log":str(self.log_dir/(self.run_id+".jsonl")),
                       "started_at":datetime.now().astimezone().isoformat()}
        self.update()

    def __getattr__(self, name):
        return getattr(self._legacy,name)

    def say(self, message):
        print(message,file=self.console,flush=True)

    def update(self, **values):
        with self._lock:
            self.latest.update(values,updated_at=datetime.now().astimezone().isoformat())
            target = self.log_dir / "latest.json"
            staged = target.with_name("latest."+self.run_id+".tmp")
            staged.write_text(json.dumps(self.latest,ensure_ascii=False,indent=2),encoding="utf-8")
            os.replace(staged,target)

    def raw(self, kind, data):
        with self._lock:
            self._detail.write(json.dumps({"run_id":self.run_id,"time":datetime.now().astimezone().isoformat(),
                                          "kind":kind,"data":data},ensure_ascii=False,default=str)+"\n")
            self._detail.flush()
        if self.verbose:
            self.say(kind+" "+json.dumps(data,ensure_ascii=False,default=str))

    def record_event(self, event_type, **payload):
        with self._lock:
            self.raw("EVENT",{"event":event_type,**payload})
            return self._legacy.record_event(event_type,**payload)

    def start_box(self, index, *args, **kwargs):
        self.say(f"[作业] 开始第 {index} 箱。")
        return self._legacy.start_box(index,*args,**kwargs)

    def finish_box(self, index, *args, **kwargs):
        result = self._legacy.finish_box(index,*args,**kwargs)
        if kwargs.get("status","completed") == "completed":
            callback = getattr(self,"on_box_finished",None)
            if callback is not None: callback(int(index))
            self.say(f"[作业] 第 {index} 箱已完成并退回动态2。")
        return result

    def record_exception(self, exc, **kwargs):
        self.raw("ERROR",{"error":str(exc),"traceback":traceback.format_exc()})
        self._legacy.record_exception(exc,**kwargs)

    @contextlib.contextmanager
    def capture(self):
        stream = _LibraryOutput(self)
        with contextlib.redirect_stdout(stream):
            try: yield
            finally: stream.flush()

    def finish(self, result):
        with self.capture(): self._legacy.finish(result)
        self.update(result=result)

    def close(self):
        self._legacy.close()
        self._detail.close()


class _LibraryOutput:
    """Keep old library chatter in files while preserving interactive prompts."""
    def __init__(self, journal):
        self.journal = journal
        self.buffer = ""
    def write(self, text):
        self.buffer += text
        while "\n" in self.buffer:
            line,self.buffer = self.buffer.split("\n",1)
            self._line(line)
        if any(key in self.buffer for key in ("按回车","回车继续","人工确认")):
            self._line(self.buffer)
            self.buffer = ""
        return len(text)
    def _line(self, text):
        if not text: return
        self.journal.raw("LIBRARY_OUTPUT",text)
        if not self.journal.verbose and any(key in text for key in ("回车","人工确认","等待同门","等待外部")):
            self.journal.say(text)
    def flush(self):
        if self.buffer:
            self._line(self.buffer)
            self.buffer = ""
    def isatty(self): return False


class SocketLog:
    """Transparent transport log; stationary mode has a strict command allowlist."""
    stationary_commands = {"getAgvStatus","getControlState","getAllMaps","get3dMaps",
        "getMapDataRedis","getMapData","buildMap3d","saveMap3d","save2dProjection",
        "stopBuild","startLocation3d","switchMap3d","initPos3d","exitPositioning",
        "switchMap","initPos","delMap"}
    def __init__(self, ws, journal, *, stationary=False):
        self.ws,self.journal,self.stationary = ws,journal,stationary
    def send(self, data):
        value = json.loads(data)
        if value.get("cmd") in ("globalLocalize","relocalize"):
            raise RuntimeError("本模块不调用自动全局搜索")
        read = value.get("cmd") == "table" and value.get("command") == "get"
        if self.stationary and value.get("cmd") not in self.stationary_commands and not read:
            raise RuntimeError("原地测试禁止行驶、货叉及TABLE写入")
        self.journal.raw("REQUEST",value)
        return self.ws.send(data)
    def recv(self):
        data = self.ws.recv()
        try: value = json.loads(data)
        except (ValueError,TypeError): value = str(data)
        self.journal.raw("RESPONSE",value)
        return data
    def __getattr__(self, name): return getattr(self.ws,name)
