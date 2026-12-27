import json
import math
import threading
import time
import unittest
import zlib
from urllib.request import Request, urlopen

from scan_web.detection import DetectionConfig
from scan_web.protocol import parse_scan
from scan_web.server import make_server
from scan_web.service import ScanService, display_points


class EventTests(unittest.TestCase):
    def setUp(self):
        self.service = ScanService(DetectionConfig())
        envelope = {'channel': 'ros', 'op': 'publish', 'topic': '/scan', 'msg': [{
            'rame_id': '/scan4_link', 'scan': [1000, 1001, 1002, 1100], 'angle_start': 0,
            'increment': .01, 'range_min': .03, 'range_max': 30, 'timeoutSec': 0}]}
        self.packet = parse_scan(envelope, self.service.frame)
        self.service.accept(self.packet)
        self.service.process_latest()

    def tearDown(self):
        self.service.close()

    def test_display_and_selection(self):
        c = DetectionConfig(min_x=-1, max_x=1, min_y=-1, max_y=1)
        points = [(-1, -1), (-1, -1), (1, 1), (0, 0), (2.01, 2.01), (2.02, 2.02),
                  (-2.01, -2.01), (-2.02, -2.02), (-1.99, -1.99)]
        shown = display_points(points, c, .1)
        self.assertEqual(shown[:4], points[:4])
        self.assertEqual(len(shown), 7)
        self.assertEqual(display_points(points, c, 0), points)
        for size in (-1, math.nan, math.inf):
            with self.assertRaises(ValueError):
                display_points(points, c, size)
        first = self.service.state(display=True)
        full = self.service.state()
        for key in ('objects', 'largest_obstacle', 'valid_count', 'roi_count'):
            self.assertEqual(first[key], full[key])
        self.assertEqual(len(first['points']), full['valid_count'])  # all inside ROI
        self.assertNotIn('points', self.service.state(True, first['display']['version']))
        self.service.update_config({'max_x': .5})
        self.assertEqual(self.service.state(True)['points'], [])
        self.service.process_latest()
        self.assertIn('points', self.service.state(True, first['display']['version']))
        self.service.fail('test')
        self.assertEqual(self.service.state(True)['points'], [])

    def test_stream_flush_reconnect_and_negotiation(self):
        server = make_server(self.service, port=0)
        worker = threading.Thread(target=server.serve_forever, daemon=True)
        worker.start()
        try:
            url = f'http://127.0.0.1:{server.server_port}/api/events'
            for encoding in ('gzip', 'identity', 'gzip;q=0'):
                with urlopen(Request(url, headers={'Accept-Encoding': encoding}), timeout=3) as response:
                    compressed = response.headers.get('Content-Encoding') == 'gzip'
                    self.assertEqual(compressed, encoding == 'gzip')
                    decoder = zlib.decompressobj(31) if compressed else None
                    text, events = '', []
                    started = time.monotonic()
                    while len(events) < 2:
                        chunk = response.read1(65536)
                        text += (decoder.decompress(chunk) if decoder else chunk).decode()
                        while '\n\n' in text:
                            event, text = text.split('\n\n', 1)
                            events.append(json.loads(next(line[6:] for line in event.splitlines() if line.startswith('data: '))))
                    self.assertLess(time.monotonic() - started, 1)
                    self.assertIn('points', events[0])
                    self.assertNotIn('points', events[1])
        finally:
            server.shutdown()
            server.server_close()
            worker.join(2)


if __name__ == '__main__':
    unittest.main()
