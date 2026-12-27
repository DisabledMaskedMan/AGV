"""One continuous subscription per trip, independent of motion segment lifetime."""
import threading
import time
from .scans import ScanDecoder,subscribe,points_from_packet
from .compute import ComputeError


class CaptureService:
    def __init__(self,controller,recorder,*,subscriber_factory=subscribe):
        self.controller=controller;self.recorder=recorder;self.factory=subscriber_factory
        self.stop_event=threading.Event();self.lock=threading.Lock();self.snapshot={}
        self.subscriber=None;self.thread=None;self.last_raw=None
        self.decoder=ScanDecoder(controller.side_cfg,clock=controller.clock)
        self.fusion_context={}
        if hasattr(controller,'fusion_context_writer'):
            controller.fusion_context_writer=self.update_context

    def update_context(self,context):
        self.fusion_context=context

    def _raw(self,packet):
        if packet['frame_id']==self.last_raw: return
        self.last_raw=packet['frame_id']
        self.recorder.put('scan',frame_id=packet['frame_id'],packet=packet,
                          received_unix_s=time.time(),source='head')

    def consume(self,packet):
        """Same fitting path for production and deterministic fake transports."""
        fit_started_at=self.controller.clock()
        started=time.perf_counter();points=points_from_packet(packet,backend=getattr(self.controller,"compute_backend",None));points_done=time.perf_counter();diag={};front_diag={}
        wall=self.controller.detector.estimate(points,frame_id=packet['frame_id'],
                                             timestamp=packet['scan_received_at'],diagnostics=diag)
        side_done=time.perf_counter()
        try:
            if self.controller.front_guided:
                front=self.controller.front_fitter.estimate(points,wall,diag,packet,self.fusion_context,front_diag)
            else:
                front=self.controller._front_estimate(packet,diagnostics=front_diag)
            front_error=None
            front_diag['reason']='ok'
        except ComputeError:
            raise
        except Exception as exc:
            front=None;front_error=str(exc);front_diag['reason']=str(exc)
        snap={'walls':wall,'front':front,'front_error':front_error,'timestamp':packet['scan_received_at'],
              'laser_offset':packet.get('laser_offset'),
              'frame_id':packet['frame_id'],'scan_ok':True,'freshness_basis':packet['scan_freshness_basis'],
              'front_pose':front_diag.get('associated_pose'),
              'front_fusion':{k:front_diag[k] for k in ('measured_valid','corridor_source','reason','coverage_m','perpendicular_error_deg') if k in front_diag},
              'compute':getattr(self.controller,'compute_info',{}),
              'fit_ms':1000*(time.perf_counter()-started),
              'fit_started_at':fit_started_at,'fit_completed_at':self.controller.clock(),
              'fit_queue_age_s':fit_started_at-packet['scan_received_at'],
              'timings_ms':{'points':1000*(points_done-started),'side':1000*(side_done-points_done),
                            'front':1000*(time.perf_counter()-side_done)}}
        self.recorder.put('observation',frame_id=packet['frame_id'],points=points.tolist(),
            walls=wall.as_dict(),side_diagnostics=diag,front=front.as_dict() if front else None,
            compute=snap['compute'],front_diagnostics=front_diag,front_error=front_error,fit_ms=snap['fit_ms'],timings_ms=snap['timings_ms'],
            fit_started_at=snap['fit_started_at'],fit_completed_at=snap['fit_completed_at'],
            fit_queue_age_s=snap['fit_queue_age_s'])
        with self.lock: self.snapshot=snap
        return snap

    def _run(self):
        last=None;error=None
        try:
            while not self.stop_event.is_set() and not self.recorder.error:
                try:
                    if self.subscriber is None:
                        self.subscriber=self.factory(self.controller.scan_url,self.controller.side_cfg,
                            decoder=self.decoder,on_packet=self._raw)
                    packet=self.subscriber.read_packet()
                    if packet['frame_id']==last:
                        self.stop_event.wait(.01);continue
                    last=packet['frame_id'];self.consume(packet);error=None
                except Exception as exc:
                    with self.lock: self.snapshot={'scan_ok':False,'error':str(exc)}
                    if str(exc)!=error:
                        self.recorder.put('event',event='scan_unavailable',reason=str(exc));error=str(exc)
                    if self.subscriber:
                        try: self.subscriber.close()
                        except Exception: pass
                    self.subscriber=None;last=None;self.stop_event.wait(.05)
        finally:
            if self.subscriber:
                try: self.subscriber.close()
                except Exception: pass

    def read(self):
        self.recorder.check()
        with self.lock: return dict(self.snapshot)

    def start(self):
        self.thread=threading.Thread(target=self._run,name='head-trip-capture',daemon=True);self.thread.start()

    def close(self):
        self.stop_event.set()
        if self.subscriber:
            try: self.subscriber.close()
            except Exception: pass
        if self.thread:
            self.thread.join(timeout=3)
            if self.thread.is_alive():
                self.recorder._fail('capture thread did not stop');raise RuntimeError('采集线程未能退出')


def _receive_process(url,side_config,packets,log_rows,results,errors,stop,factory=subscribe):
    """Own the socket/decoder and raw-log encoding queues outside control's GIL."""
    import queue
    import signal
    signal.signal(signal.SIGINT,signal.SIG_IGN)
    subscriber=None;last_raw=None;last_fit=None;last_error=None;record_failure=None
    decoder=ScanDecoder(side_config)
    def record(kind,**payload):
        nonlocal record_failure
        if record_failure:raise RuntimeError(record_failure)
        try:log_rows.put_nowait({'kind':kind,'t':time.monotonic(),**payload})
        except queue.Full:
            record_failure='bounded log queue overflow in scan receiver'
            raise RuntimeError(record_failure)
    def raw(packet):
        nonlocal last_raw
        if packet['frame_id']==last_raw:return
        record('scan',frame_id=packet['frame_id'],packet=packet,
               received_unix_s=time.time(),source='head')
        last_raw=packet['frame_id']
    def offer_fit(packet):
        while not stop.is_set():
            try:packets.put_nowait(packet);return
            except queue.Full:
                try:packets.get_nowait()
                except queue.Empty:stop.wait(.001)
    try:
        while not stop.is_set():
            # The subscriber reader may catch callback errors and later clear
            # its temporary error slot. A required-record failure stays fatal.
            if record_failure:raise RuntimeError(record_failure)
            try:
                if subscriber is None:
                    subscriber=factory(url,side_config,decoder=decoder,on_packet=raw)
                packet=subscriber.read_packet()
                if packet['frame_id']==last_fit:
                    stop.wait(.005);continue
                last_fit=packet['frame_id'];offer_fit(packet);last_error=None
            except Exception as exc:
                # Raw recording failures are fatal, never reconnect-and-forget.
                if str(exc).startswith('bounded log queue overflow'):raise
                if str(exc)!=last_error:
                    record('event',event='scan_unavailable',reason=str(exc))
                    results.put(('scan_unavailable',str(exc),None),timeout=.5)
                    last_error=str(exc)
                if subscriber:
                    subscriber.close();subscriber=None
                last_fit=None;stop.wait(.05)
    except BaseException as exc:
        errors.send(type(exc).__name__+': '+str(exc))
    finally:
        if subscriber:
            try:subscriber.close()
            except Exception:pass
        # Keep the fitter alive until this sender has flushed complete queue
        # messages. Cancelling the feeder can leave a partial pickle in the
        # pipe: even get(timeout=...) then blocks forever inside recv_bytes.
        # close() joins this receiver before signalling fit_stop.
        if hasattr(packets,'close'):
            packets.close()
            packets.join_thread()
        errors.close()



def _update_pose_context(service, pose_history, packet, stop):
    import numpy as np
    began=time.monotonic(); deadline=began+.1
    stamp=packet['scan_received_at']; samples=None; busy=False
    while True:
        samples=pose_history.read()
        busy=samples is None
        if samples is not None and len(samples):
            nearest=float(np.min(np.abs(samples[:,3]-stamp)))
            if nearest<=.1+1e-9 or samples[0,3]>stamp or samples[-1,3]>=stamp:
                break
        if time.monotonic()>=deadline or stop.is_set(): break
        stop.wait(min(.002,max(0,deadline-time.monotonic())))
    info={'scan_at':stamp,'retry_s':time.monotonic()-began,
          'cache_busy':busy,'oldest_at':None,'newest_at':None,'nearest_delta_s':None}
    if samples is not None and len(samples):
        info.update(oldest_at=float(samples[0,3]),newest_at=float(samples[-1,3]),
                    nearest_delta_s=float(samples[np.argmin(np.abs(samples[:,3]-stamp)),3]-stamp))
        service.update_context(dict(service.fusion_context, poses=samples,
                                    issued_at=float(samples[-1, 3]),association_diagnostics=info))
    elif isinstance(service.fusion_context.get('poses'),list) and service.fusion_context['poses']:
        service.update_context(dict(service.fusion_context,association_diagnostics=info))
    else:
        service.update_context(dict(service.fusion_context,poses=[],issued_at=-float('inf'),association_diagnostics=info))


def _fit_process(config,side_config,entry,packets,results,stop,contexts=None,pose_history=None):
    """No sockets in this process; fit the latest packet delivered by receiver."""
    import queue
    import signal
    signal.signal(signal.SIGINT,signal.SIG_IGN)
    from .mapping import HeadMotionController
    from .recording import compact_observation
    class Buffer:
        def __init__(self):self.row=None
        def put(self,kind,**row):self.row=row;return True
    buffer=Buffer()
    controller=HeadMotionController(None,config,side_config=side_config,entry_direction=entry)
    service=CaptureService(controller,buffer)
    try:
        while not stop.is_set():
            try:packet=packets.get(timeout=.1)
            except queue.Empty:continue
            while True:
                try:packet=packets.get_nowait()
                except queue.Empty:break
            if contexts is not None and controller.front_guided:
                # Use the available real samples immediately. Never wait for
                # a later pose to bracket this scan's receive timestamp.
                try:
                    while True:
                        update = contexts.get_nowait()
                        if pose_history is not None:
                            update = dict(service.fusion_context, **update)
                        service.update_context(update)
                except queue.Empty:
                    pass
                if pose_history is not None:
                    _update_pose_context(service,pose_history,packet,stop)
            snapshot=service.consume(packet)
            # Replace repeated point coordinate arrays before crossing either
            # process queue. The viewer reconstructs their exact saved indices.
            row=compact_observation({'kind':'observation',**buffer.row})
            row.pop('kind')
            results.put(('observation',snapshot,row),timeout=1)
    except BaseException as exc:
        try:results.put(('error',str(exc),None),timeout=.2)
        except Exception:pass


class ProcessCaptureService(CaptureService):
    """Keep ROS decoding, fitting and disk encoding on independent processes."""
    def __init__(self,controller,recorder,**kw):
        import multiprocessing
        super().__init__(controller,recorder,**kw)
        context=multiprocessing.get_context('spawn')
        self.packets=context.Queue(maxsize=2);self.results=context.Queue(maxsize=8)
        self.contexts=context.Queue(maxsize=1)
        from .pose_source import SharedPoseHistory
        self.pose_history=SharedPoseHistory(context)
        self._pose_metadata=None
        self.receive_stop=context.Event()
        self._receive_errors,child_errors=context.Pipe(duplex=False)
        self.receive_worker=context.Process(target=_receive_process,args=(controller.scan_url,
            controller.side_cfg,self.packets,recorder.queue,self.results,child_errors,self.receive_stop,
            self.factory),name='head-scan-receiver',daemon=True)
        self._child_receive_errors=child_errors
        self.fit_stop=context.Event()
        self.fit_worker=context.Process(target=_fit_process,args=(controller.config,controller.side_cfg,
            controller.entry,self.packets,self.results,self.fit_stop,self.contexts,self.pose_history),name='head-wall-fit',daemon=True)
        self.collector=None

    def update_context(self,context):
        import queue
        if not hasattr(self,'contexts'):
            return super().update_context(context)
        if hasattr(self, 'pose_history'):
            import numpy as np
            samples = context.get('poses')
            if isinstance(samples, np.ndarray):
                self.pose_history.publish(samples)
                # Positions travel through the shared cache at acquisition
                # rate. Queue only reference/config changes, not every sample.
                context = {k: v for k, v in context.items() if k not in ('poses', 'issued_at')}
                if context == self._pose_metadata:
                    return
        try:self.contexts.put_nowait(context)
        except queue.Full:
            try:self.contexts.get_nowait()
            except queue.Empty:return
            try:self.contexts.put_nowait(context)
            except queue.Full:return
        self._pose_metadata=context

    def consume(self,packet):
        import queue
        # Dropping an unprocessed fit request is intentional latest-only behavior;
        # _raw has already preserved every independently decoded frame.
        while not self.stop_event.is_set():
            try:self.packets.put_nowait(packet);break
            except queue.Full:
                try:self.packets.get_nowait()
                except queue.Empty:time.sleep(.001)
        return None

    def _collect(self):
        import queue
        while not self.stop_event.is_set() or self.fit_worker.is_alive():
            try:
                if self._receive_errors.poll():
                    self.recorder._fail('scan receiver: '+self._receive_errors.recv());return
            except EOFError:pass
            if not self.stop_event.is_set() and self.receive_worker.exitcode is not None:
                self.recorder._fail('scan receiver exited unexpectedly');return
            try:kind,snap,row=self.results.get(timeout=.1)
            except queue.Empty:
                if not self.stop_event.is_set() and self.fit_worker.exitcode is not None:
                    self.recorder._fail('wall fit process exited unexpectedly');return
                continue
            if kind=='error':self.recorder._fail('wall fit process: '+snap);return
            if kind=='scan_unavailable':
                with self.lock:self.snapshot={'scan_ok':False,'error':snap}
                continue
            snap['result_transfer_s']=self.controller.clock()-snap['fit_completed_at']
            row['result_transfer_s']=snap['result_transfer_s']
            self.recorder.put('observation',**row)
            with self.lock:self.snapshot=snap
        while True:
            try:kind,snap,row=self.results.get_nowait()
            except queue.Empty:break
            if kind=='observation':self.recorder.put('observation',**row)
            elif kind=='error':self.recorder._fail('wall fit process: '+snap)

    def start(self):
        self.fit_worker.start()
        self.receive_worker.start();self._child_receive_errors.close()
        self.collector=threading.Thread(target=self._collect,name='head-fit-results',daemon=True)
        self.collector.start()

    def close(self):
        self.stop_event.set();self.receive_stop.set()
        try:
            self.receive_worker.join(timeout=5)
            if self.receive_worker.is_alive():
                self.recorder._fail('scan receiver did not stop');self.receive_worker.terminate();self.receive_worker.join()
            if self.receive_worker.exitcode:
                self.recorder._fail('scan receiver exit code '+str(self.receive_worker.exitcode))
        finally:
            self.fit_stop.set()
            self.fit_worker.join(timeout=3)
            if self.fit_worker.is_alive():
                self.recorder._fail('wall fit process did not stop');self.fit_worker.terminate();self.fit_worker.join()
            if self.collector:self.collector.join(timeout=3)
            if self.collector and self.collector.is_alive():self.recorder._fail('fit result collector did not stop')
            try:
                if self._receive_errors.poll():self.recorder._fail('scan receiver: '+self._receive_errors.recv())
            except EOFError:pass
            self._receive_errors.close()
            for q in (self.packets,self.results,self.contexts):q.cancel_join_thread();q.close()
