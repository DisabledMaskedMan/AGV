"""Read-only, bounded status watcher while map coordinates are transitioning."""
import math
import threading


class StandstillMonitor:
    def __init__(self, url, safe, *, connector=None, reader=None, interval=.2):
        self.url,self.safe,self.connector,self.reader,self.interval=url,safe,connector,reader,interval
        self.stop_event=threading.Event();self.ready=threading.Event()
        self.error=None;self.socket=None;self.thread=None

    def __enter__(self):
        self.thread=threading.Thread(target=self._run,name='head-map-stop-guard',daemon=True)
        self.thread.start()
        if not self.ready.wait(1.5):
            self.close();raise TimeoutError('切图停车状态守卫启动超时')
        try:self.check()
        except BaseException:self.close();raise
        return self

    def _run(self):
        try:
            if self.reader is None:
                import websocket
                from FirstAutoTestV8.transport.table_client import TableClient
                self.socket=(self.connector or websocket.create_connection)(self.url,timeout=.5)
                client=TableClient(self.socket,timeout=.5)
                read=lambda:client.request({'cmd':'getAgvStatus'},predicate=lambda r:r.get('cmd')=='agvStatus_result')['data']
            else:read=self.reader
            while not self.stop_event.is_set():
                status=read();self.safe(status)
                speed=status.get('agvSpeed') or {}
                v,w=float(speed.get('x',float('nan'))),float(speed.get('t',float('nan')))
                if (status.get('movement') not in (0,False,'0') or not math.isfinite(v)
                        or not math.isfinite(w) or abs(v)>.001 or abs(w)>.001):
                    raise RuntimeError('切图期间车辆运动或速度反馈无效，停止后续初始化')
                self.ready.set()
                self.stop_event.wait(self.interval)
        except Exception as exc:
            self.error=exc;self.ready.set()
        finally:
            if self.socket is not None:
                try:self.socket.close(timeout=0)
                except Exception:pass

    def check(self):
        if self.error is not None:
            raise RuntimeError('切图停车状态检查失败: '+str(self.error)) from self.error

    def close(self):
        self.stop_event.set()
        if self.thread is not None:self.thread.join(1.2)
        if self.thread is not None and self.thread.is_alive():
            if self.socket is not None and hasattr(self.socket,'abort'):self.socket.abort()
            self.thread.join(.6)
            if self.thread.is_alive():raise RuntimeError('切图停车状态守卫未退出')

    def __exit__(self,kind,value,tb):
        self.close()
        if kind is None:self.check()
