"""Throttled scan subscriber used exclusively by the read-only viewer."""
import json
import time

from .bootstrap import legacy_path
from .scans import ScanDecoder


def subscribe_viewer(url, config, *, timeout=.75):
    legacy_path()
    from FirstAutoTestV8.table_api import RosScanSubscriber

    class ViewerSubscriber(RosScanSubscriber):
        def __init__(self):
            self.decoder=ScanDecoder(config)
            self.next_decode=0.0
            super().__init__(url, topic=config['scan_topic'], scan_name=config['scan_name'],
                             timeout=timeout, latest_only=True,
                             max_scan_age_s=config['max_scan_age_s'])

        def _read_stream_packet(self):
            deadline=time.monotonic()+self.timeout
            while time.monotonic()<deadline:
                self.ws.settimeout(max(.01,deadline-time.monotonic()))
                raw=self.ws.recv()
                now=time.monotonic()
                if now<self.next_decode:
                    continue
                self.next_decode=now+.25
                response=json.loads(raw)
                if isinstance(response,dict):
                    packet=self.decoder.decode(response)
                    if packet is not None:
                        return packet
            raise TimeoutError('waiting for configured head lidar')

    return ViewerSubscriber()
