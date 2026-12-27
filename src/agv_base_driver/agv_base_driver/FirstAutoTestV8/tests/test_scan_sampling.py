"""Raw-frame deduplication, without a vehicle connection."""
import unittest
from unittest.mock import patch
from FirstAutoTestV8.transport.scan_sampling import ScanSampler


class SamplingTests(unittest.TestCase):
    def sampler(self, enabled=True, slope=False):
        return ScanSampler(dict(scan_require_unique_frames=enabled,
                                scan_unique_timeout_s=20., scan_duplicate_retry_s=.2),
                           slope=slope, target=3)

    @patch('FirstAutoTestV8.transport.scan_sampling.time.sleep')
    def test_nonconsecutive_duplicates_and_warmup(self, sleep):
        s = self.sampler()
        source = iter([8, 8, 8, 7, 8, 7, 6])
        def read(ws):
            return {'scan': [next(source), 1]}
        s.read(None, read, discarded=True)
        frames = [s.read(None, read, discarded=False)['scan'][0] for _ in range(3)]
        self.assertEqual(frames, [8, 7, 6])
        self.assertEqual((s.stats['requests'], s.stats['duplicates']), (7, 3))
        self.assertEqual(sleep.call_count, 3)

    def test_no_carriage_when_all_roi_empty(self):
        s = self.sampler()
        for i in (1, 2):
            s.read(None, lambda ws: {'scan': [i]}, discarded=False)
            s.record_empty_roi(1)
        s.read(None, lambda ws: {'scan': [3]}, discarded=False)
        with self.assertRaisesRegex(RuntimeError, '未检测到车厢'):
            s.record_empty_roi(1)

    def test_empty_packet_and_communication_error_differ(self):
        s = self.sampler()
        with self.assertRaisesRegex(ValueError, '未检测到车厢'):
            s.read(None, lambda ws: {'scan': []}, discarded=False)
        def disconnected(ws):
            raise ConnectionError('offline')
        with self.assertRaisesRegex(ConnectionError, 'offline'):
            s.read(None, disconnected, discarded=False)

    def test_disabled_and_slope(self):
        for s in [self.sampler(False), self.sampler(slope=True)]:
            for _ in range(3):
                s.read(None, lambda ws: {'scan': [1]}, discarded=False)
            self.assertEqual(s.stats['retained'], 3)
            self.assertEqual(s.stats['duplicates'], 0)

    def test_timeout_and_restore(self):
        class Socket:
            timeout = 4.
            def gettimeout(self):
                return self.timeout
            def settimeout(self, t):
                self.timeout = t
        ws = Socket()
        s = self.sampler()
        elapsed = [0.]
        def advance(dt):
            elapsed[0] += dt
        def read(ws):
            return {'scan': [123]}
        with patch('FirstAutoTestV8.transport.scan_sampling.time.monotonic', lambda: elapsed[0]), \
             patch('FirstAutoTestV8.transport.scan_sampling.time.sleep', advance):
            s.read(ws, read, discarded=False)
            with self.assertRaisesRegex(TimeoutError, '1/3'):
                s.read(ws, read, discarded=False)
        self.assertAlmostEqual(elapsed[0], 20.)
        self.assertEqual(ws.timeout, 4.)
        self.assertEqual(s.stats['retained'], 1)
