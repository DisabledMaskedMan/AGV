"""Latest-only scan stream. Calibration is consumed, never configured here."""
import hashlib
import json
import math
import time
import numpy as np
from .bootstrap import legacy_path

def points_from_packet(packet,backend=None):
    """Sensor-origin distances, axes rotated by upstream yaw exactly once."""
    start, step = float(packet['angle_start']), float(packet['increment'])
    low, high = float(packet['range_min']), float(packet['range_max'])
    if not all(math.isfinite(v) for v in (start,step,low,high)) or step==0 or not 0<=low<high:
        raise ValueError('invalid scan geometry')
    offset = packet.get('laser_offset') or {}
    angle = float(offset.get('yaw',0.0)) if isinstance(offset,dict) else float(offset[2])
    if not math.isfinite(angle): raise ValueError('invalid upstream yaw')
    raw=packet['scan']
    try:
        millimeters=np.asarray(raw,dtype=float)
        radii=millimeters/1000.0
    except (ValueError,TypeError):
        def number(value):
            try: return float(value)/1000.0
            except (ValueError,TypeError): return math.nan
        radii=np.array([number(value) for value in raw])
        millimeters=radii*1000.0
    from . import compute
    if compute.resolve(backend)=="cpp":
        return compute.call("scan",millimeters,start,step,low,high,angle)
    mask=np.isfinite(radii)&(radii>=low)&(radii<=high)
    angles=start+np.nonzero(mask)[0]*step+angle
    return np.column_stack((radii[mask]*np.cos(angles),radii[mask]*np.sin(angles)))

class ScanDecoder:
    def __init__(self, config, clock=time.monotonic):
        self.cfg,self.clock=config,clock
        self.signature=self.updated=self.last_source_time=None
        self.last_sequence=None
        self._last_input_key=self._last_packet=None

    def decode(self,response):
        if response.get('op')!='publish' or response.get('topic')!=self.cfg['scan_topic']:
            return None
        message=response.get('msg')
        item=None;unit='mm'
        if isinstance(message,list):
            item=next((x for x in message if isinstance(x,dict) and x.get('name')==self.cfg['scan_name']),None)
        elif isinstance(message,dict) and 'ranges' in message:
            unit='m'
            item={'scan':message['ranges'],'header':message.get('header',{}),
                  'angle_start':message.get('angle_min'),'increment':message.get('angle_increment'),
                  'range_min':message.get('range_min'),'range_max':message.get('range_max')}
            if 'laserOffset' in message: item['laserOffset']=message['laserOffset']
        if item is None: return None
        header=item.get('header') or {}
        frame=str(item.get('rame_id') or item.get('frame_id') or header.get('frame_id','')).lstrip('/')
        if frame!=self.cfg['scan_frame'].lstrip('/'):
            raise ValueError('head lidar frame mismatch: '+repr(frame))
        if float(item.get('timeoutSec',0))>0: raise ValueError('upstream lidar timeout')
        raw_source=message if isinstance(message,dict) else item
        # The bridge republishes the same selected scan several times among
        # multi-lidar updates. Compare immutable input values before converting
        # thousands of ranges, JSON-hashing and projecting identical points.
        # New source stamps/sequences and calibration/geometry still take the
        # full validation path; duplicate messages never renew scan freshness.
        input_key=(unit,frame,tuple(item['scan']),
                   tuple(item.get(k) for k in ('angle_start','increment','range_min','range_max')),
                   json.dumps(header,sort_keys=True),item.get('seq'),
                   json.dumps(item.get('laserOffset',item.get('laser_offset')),sort_keys=True))
        if input_key==self._last_input_key:
            return dict(self._last_packet,source_raw=raw_source,source_header=header,
                        message_received_at=self.clock())
        values=[float(v)*(1000 if unit=='m' else 1) for v in item['scan']]
        if not values: raise ValueError('empty scan')
        packet={k:float(item[k]) for k in ('angle_start','increment','range_min','range_max')}
        packet.update(source_raw=raw_source,scan=values,source_frame=frame,source_header=header,
                      source_name=self.cfg['scan_name'],source_topic=self.cfg['scan_topic'],
                      source_range_unit=unit,source_timeout_sec=item.get('timeoutSec',0))
        # Do not overwrite existing calibration or introduce new calibration inputs.
        offset=item.get('laserOffset',item.get('laser_offset'))
        if offset is not None:
            if isinstance(offset,dict): offset=[offset[k] for k in ('x','y','yaw')]
            if len(offset)<3 or not all(math.isfinite(float(v)) for v in offset[:3]):
                raise ValueError('invalid upstream laserOffset')
            packet['laser_offset']=dict(zip(('x','y','yaw'),map(float,offset[:3])))
        stamp=header.get('stamp');sequence=header.get('seq',item.get('seq'))
        source_time=None
        if isinstance(stamp,dict):
            source_time=float(stamp.get('sec',stamp.get('secs',0)))+1e-9*float(stamp.get('nanosec',stamp.get('nsecs',0)))
            if source_time==0: source_time=None
        elif isinstance(stamp,(int,float)) and stamp>0: source_time=float(stamp)
        if source_time is not None and not math.isfinite(source_time): raise ValueError('invalid source time')
        if source_time is not None and self.last_source_time is not None and source_time<self.last_source_time:
            raise ValueError('source time moved backwards')
        if source_time is None and sequence is not None:
            sequence=int(sequence)
            if self.last_sequence is not None and sequence<self.last_sequence:
                raise ValueError('source sequence moved backwards')
            self.last_sequence=sequence
        if source_time is not None or sequence is not None:
            signature=json.dumps(('stamp',source_time) if source_time is not None else ('sequence',sequence))
            basis='source_stamp_or_sequence'
        else:
            signature=hashlib.sha256(json.dumps([packet[k] for k in ('scan','angle_start','increment')],allow_nan=True).encode()).hexdigest()
            basis='content_change'
        now=self.clock()
        if signature!=self.signature:
            self.signature,self.updated=signature,now
        if source_time is not None: self.last_source_time=source_time
        packet.update(scan_received_at=self.updated,message_received_at=now,
                      frame_id=signature,scan_freshness_basis=basis)
        points_from_packet(packet)  # validate before publishing to the control loop
        self._last_input_key=input_key;self._last_packet=packet
        return packet

def subscribe(url, config, *, timeout=.25, decoder=None, on_packet=None):
    legacy_path()
    from FirstAutoTestV8.table_api import RosScanSubscriber
    class HeadSubscriber(RosScanSubscriber):
        def __init__(self):
            self.decoder=decoder if decoder is not None else ScanDecoder(config)
            super().__init__(url,topic=config['scan_topic'],scan_name=config['scan_name'],
                             timeout=timeout,latest_only=True,max_scan_age_s=config['max_scan_age_s'])
        def _read_stream_packet(self):
            deadline=time.monotonic()+self.timeout
            while time.monotonic()<deadline:
                self.ws.settimeout(max(.01,deadline-time.monotonic()))
                response=json.loads(self.ws.recv())
                if isinstance(response,dict):
                    packet=self.decoder.decode(response)
                    if packet is not None:
                        if on_packet is not None: on_packet(packet)
                        return packet
            raise TimeoutError('waiting for configured head lidar')
    return HeadSubscriber()
