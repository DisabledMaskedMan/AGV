"""One independent controller per websocket endpoint; never signal another process."""
import hashlib
import json
import os
import sys
import tempfile
import threading
_local = threading.local()
from pathlib import Path


class RunLock:
    def __init__(self, endpoint):
        token = hashlib.sha256(endpoint.encode()).hexdigest()[:20]
        self.path = Path(tempfile.gettempdir()) / ("dm3d_controller_"+token+".lock")
        self.fd = None
        self.entries = []
        self._mutex = threading.RLock()
    def __enter__(self):
        if not self._mutex.acquire(blocking=False):
            raise RuntimeError('controller lock object is held by another thread')
        try:
            return self._enter()
        except BaseException:
            self._mutex.release()
            raise

    def _enter(self):
        held = getattr(_local, "held", {}) if getattr(_local, 'pid', None)==os.getpid() else {}
        _local.pid=os.getpid()
        if str(self.path) in held:
            self.entries.append(True)
            return self
        self.fd = os.open(self.path,os.O_CREAT|os.O_RDWR,0o600)
        try:
            if sys.platform == "win32":
                import msvcrt
                if os.fstat(self.fd).st_size == 0: os.write(self.fd,b' ')
                os.lseek(self.fd,0,os.SEEK_SET)
                msvcrt.locking(self.fd,msvcrt.LK_NBLCK,1)
            else:
                import fcntl
                fcntl.flock(self.fd,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except OSError:
            os.close(self.fd);self.fd=None
            raise RuntimeError("已有独立模块在运行，禁止同时控制") from None
        os.lseek(self.fd,0,os.SEEK_SET)
        data=json.dumps({"pid":os.getpid(),"owner":"DynamicMapping3D"}).encode()
        os.write(self.fd,data);os.ftruncate(self.fd,len(data))
        held[str(self.path)] = self.fd
        _local.held = held
        self.entries.append(False)
        return self
    def __exit__(self,*args):
        try:
            self._exit()
        finally:
            self._mutex.release()

    def _exit(self):
        if self.entries.pop():
            return
        if self.fd is not None:
            _local.held.pop(str(self.path), None)
            # Keep the inode: unlinking a lock file can let a second process
            # lock a different inode while an existing controller still runs.
            if sys.platform == "win32":
                import msvcrt
                os.lseek(self.fd,0,os.SEEK_SET)
                msvcrt.locking(self.fd,msvcrt.LK_UNLCK,1)
            os.close(self.fd);self.fd=None


def controller_lock_held(endpoint):
    """Probe the kernel lock without changing its owner or lock-file content."""
    path = RunLock(endpoint).path
    try:
        fd = os.open(path, os.O_RDWR)
    except FileNotFoundError:
        return False
    try:
        try:
            if sys.platform == 'win32':
                import msvcrt
                os.lseek(fd, 0, os.SEEK_SET)
                msvcrt.locking(fd, msvcrt.LK_NBLCK, 1)
                msvcrt.locking(fd, msvcrt.LK_UNLCK, 1)
            else:
                import fcntl
                fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                fcntl.flock(fd, fcntl.LOCK_UN)
            return False
        except OSError:
            return True
    finally:
        os.close(fd)


def check_legacy_processes():
    if not Path('/proc').is_dir(): return
    for p in Path('/proc').glob('[0-9]*'):
        try:
            if int(p.name) == os.getpid(): continue
            args = p.joinpath('cmdline').read_bytes().split(b'\0')
            if (b'experiments.head_lidar_mapping' in args and
                    any(a==b'--stage' or a.startswith(b'--stage=') for a in args)):
                raise RuntimeError("实验建图入口仍在运行，请先结束它：PID "+p.name)
            if any(len(a)<250 and any(token in a for token in (
                    b'FirstAutoTestV8.main',b'FirstAutoTestV8.fixed_main',b'map3d_stationary')) for a in args):
                raise RuntimeError("旧模式或原地测试进程仍在运行，请先结束它：PID "+p.name)
        except (OSError,ValueError): continue
