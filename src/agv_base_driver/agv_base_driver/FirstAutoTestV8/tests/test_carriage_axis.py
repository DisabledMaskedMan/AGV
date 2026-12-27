"""Synthetic scans and rigid-transform checks. No controller required."""
import math
import unittest
import numpy as np
from dataclasses import replace

from FirstAutoTestV8.tests.test_box_layout_preview import fake_scan
from FirstAutoTestV8.diagnostics.compare_box_layouts import compare, CONFIG
from FirstAutoTestV8.core.carriage_axis import measure_axis, candidate, selected, place, axis_frame, comparison, planning_yaw
from FirstAutoTestV8.core.box_geometry import local_xy, rear_reference, POINTS
from FirstAutoTestV8.core.door_frame_preview import local_frames


class CarriageAxis(unittest.TestCase):
    def setUp(self):
        self.s = fake_scan(4., -2., math.pi-.001, 2.12)
        self.opts = dict(CONFIG['point20_base_algorithm2'], 中线计算方式=2)
        self.x = np.linspace(.25, 3.8, 100)
        y = .004*self.x-.006
        self.left = np.c_[self.x, y]
        self.right = np.c_[self.x, y+2.12]
        self.both = np.vstack([self.left, self.right])
        self.axis = (.004, -.006)

    def test_printed_axis_matches_planning_and_fallback(self):
        cfg = dict(CONFIG, point20_base_algorithm2=self.opts, 六箱定位算法=2)
        diag = {'joint_axis': measure_axis(self.s, [self.both]*5)}
        for data, offset, label in [(diag, -.006, '左右墙联合拟合'), ({}, 0., '已回退')]:
            text = comparison(self.s, cfg, data)
            theta = self.s.carriage_angle
            x = 4. - (1.06 + offset)*math.sin(theta)
            y = -2. + (1.06 + offset)*math.cos(theta)
            yaw = planning_yaw(self.s, cfg, data)
            self.assertIn(label, text)
            self.assertIn(f'中线前墙截面（地图 x, y, yaw）=({x:.4f}, {y:.4f}, {yaw:.6f})  (m, m, rad)',
                          text.splitlines())
            for label, dist in [('门口截面中线点', self.s.carriage_length/math.cos(yaw-theta)),
                                ('第1箱20点在中线上的垂足', self.opts['前后偏移'])]:
                px, py = x+dist*math.cos(yaw), y+dist*math.sin(yaw)
                self.assertIn(f'{label}（地图 x, y, yaw）=({px:.6f}, {py:.6f}, {yaw:.6f})  (m, m, rad)',
                              text.splitlines())
            if data:
                self.assertLess(yaw, 0.)  # crosses +pi

    def test_ribs_noise_door_and_outliers(self):
        cloud = np.vstack([self.both, [[.1,.04],[4.20,.044],[2.,.09],[1.9,np.nan]],
                           np.c_[self.x[32:40],np.full(8,.034)]])
        data = measure_axis(self.s, [cloud, self.both, self.both, self.both+[0.,.02], self.left])
        self.assertEqual(data['valid'], 4)
        np.testing.assert_allclose(candidate(self.s, {'joint_axis':data}), self.axis, atol=1e-10)

    def test_fallback_and_duplicate(self):
        for bad in (self.left,self.right,self.both[::15],self.both[self.both[:,0]<1.5]):
            data = measure_axis(self.s, [self.both,self.both,bad,bad,bad])
            self.assertIsNone(selected(self.s,self.opts,{'joint_axis':data}))
        frame = dict(pose=dict(x=0,y=0,yaw=0),
                     laser=dict(laserOffset=[0,0,0],angle_start=0,increment=.01,scan=[3000]*50))
        self.assertEqual(len(list(local_frames(self.s,[frame]*5,{}))),1)
        with self.assertRaises(ValueError):
            selected(self.s,dict(self.opts,中线计算方式=3),{})
        data = measure_axis(self.s,[self.both]*3)
        self.assertIsNone(candidate(replace(self.s,carriage_width=2.15),{'joint_axis':data}))

    def test_rigid_points_and_independent_door(self):
        original, old = compare(self.s)
        for a,b in [(0.,0.),(.06,None),(.0856,.029),(.02,0.)]:
            door=dict(width_m=2.12,length_m=4.25,left_m=a,right_m=b)
            ref=rear_reference(self.s,self.opts,door)
            new=place(self.s,original,self.opts,ref,self.axis)
            frame=axis_frame(self.s,self.axis)
            for t,u in zip(old,new):
                for num in (15,*POINTS):
                    before,after=[getattr(item,f'point_{num}') for item in (t,u)]
                    if before is None:
                        self.assertIsNone(after)
                        continue
                    p,q=local_xy(self.s,before),local_xy(frame,after)
                    self.assertAlmostEqual(p[0],q[0])
                    if not ref.use_door or t.box_index<=4:
                        self.assertAlmostEqual(p[1],q[1])
                    self.assertAlmostEqual(math.sin(after[2]-before[2]-math.atan(.004)),0)
            if ref.use_door:
                mid=1.06+((a-b)/2+.006-.004*4.25)/math.hypot(1,.004)
                self.assertAlmostEqual(local_xy(frame,new[4].point_20)[1],mid-.51)
                self.assertAlmostEqual(local_xy(frame,new[5].point_20)[1],mid+.51)


class SixScanYaw(unittest.TestCase):
    def test_scoped_absolute_yaw_and_raw_reprojection(self):
        from FirstAutoTestV8.transport.scan_sampling import ScanSampler, six_scan_yaw
        cfg = dict(carriage_detection_mode='fixed_model', 六箱定位算法=2, six_scan_yaw_rad=-.01145)
        laser = dict(laserOffset=[0.,0.,-.0188], scan=[1000], angle_start=0., increment=.01)
        packet = dict(raw_laser=laser, laser_offset=dict(x=0., y=0., yaw=-.0188))
        def read():
            sampler = ScanSampler({}, slope=False, target=1)
            out = sampler.read(None, lambda _: packet, discarded=False)
            return out, sampler.stats
        for c, frame in [(cfg, 'carriage_local'), (dict(cfg, 六箱定位算法=1), 'global_map'),
                         (dict(cfg, six_scan_yaw_rad=None), 'global_map'),
                         (dict(cfg, carriage_detection_mode='fixed_model_slope'), 'global_map')]:
            with six_scan_yaw(c, frame):
                self.assertIs(read()[0], packet)
        with six_scan_yaw(cfg, 'global_map'):
            out, stats = read()
            self.assertEqual(out['laser_offset']['yaw'], -.01145)
            self.assertEqual(packet['laser_offset']['yaw'], -.0188)
            self.assertEqual(out['raw_laser']['laserOffset'][2], -.0188)
            packet['laser_offset']['yaw'] = -.01145
            self.assertEqual(read()[0]['laser_offset']['yaw'], -.01145)
        scan = fake_scan(0.,0.,0.,2.12)
        frames = [dict(pose=dict(x=0., y=0., yaw=0.), laser=laser)]
        for diag, expected in [({}, -.0188), (dict(sampling=stats), -.01145)]:
            xy = next(local_frames(scan, frames, diag))[0]
            self.assertAlmostEqual(math.atan2(xy[1],xy[0]), expected)
        packet['laser_offset']['yaw'] = .05
        with self.assertRaises(RuntimeError), six_scan_yaw(cfg, 'global_map'):
            read()
        self.assertIs(read()[0], packet)

    def test_y_and_yaw_trial(self):
        from FirstAutoTestV8.transport.scan_sampling import ScanSampler, six_scan_extrinsics
        from FirstAutoTestV8.core.door_frame_preview import effective_laser_offset
        cfg = dict(carriage_detection_mode='fixed_model', 六箱定位算法=2,
                   six_scan_y_m=.0355, six_scan_yaw_rad=-.01145)
        laser = dict(laserOffset=[.925,.020,-.0188], scan=[1000], angle_start=0., increment=.01)
        packet = dict(raw_laser=laser, laser_offset=dict(x=.925, y=.020, yaw=-.0188))
        s = ScanSampler({}, slope=False, target=1)
        def read(p=packet, discard=False):
            return s.read(None, lambda _: p, discarded=discard)
        for c, frame in [(cfg, 'carriage_local'), (dict(cfg, 六箱定位算法=1), 'global_map'),
                         (dict(cfg, six_scan_y_m=None, six_scan_yaw_rad=None), 'global_map'),
                         (dict(cfg, carriage_detection_mode='fixed_model_slope'), 'global_map')]:
            with six_scan_extrinsics(c, frame):
                self.assertIs(read(), packet)
        with six_scan_extrinsics(cfg, 'global_map'):
            self.assertIs(read(discard=True), packet)
            out = read()
            self.assertEqual(out['laser_offset'], dict(x=.925, y=.0355, yaw=-.01145))
            self.assertEqual(packet['laser_offset'], dict(x=.925, y=.020, yaw=-.0188))
            self.assertEqual(out['raw_laser']['laserOffset'], [.925,.020,-.0188])
            diag = dict(sampling=s.stats)
            self.assertEqual(effective_laser_offset(laser, diag), (.925, .0355, -.01145))
            self.assertEqual(effective_laser_offset(laser, {}), (.925, .020, -.0188))
            frame = dict(pose=dict(x=0., y=0., yaw=math.pi/2), laser=laser)
            xy = next(local_frames(fake_scan(), [frame], diag))[0]
            np.testing.assert_allclose(xy, [-.0355+math.sin(.01145), .925+math.cos(.01145)])
            with self.assertRaises(RuntimeError):
                read(out)  # a controller change mid-scan must be detected
            s = ScanSampler({}, slope=False, target=1)
            self.assertEqual(read(out)['laser_offset'], out['laser_offset'])
        self.assertIs(read(), packet)
        for bad in (True, float("nan"), 35.5):
            with self.assertRaises(ValueError), six_scan_extrinsics(dict(cfg, six_scan_y_m=bad), 'global_map'):
                read()
        s = ScanSampler({}, slope=False, target=1)
        with self.assertRaises(RuntimeError), six_scan_extrinsics(cfg, 'global_map'):
            read(dict(packet, laser_offset=dict(packet['laser_offset'], y=.03)))
        self.assertIs(read(), packet)
        with six_scan_extrinsics(dict(cfg, six_scan_yaw_rad=None), 'global_map'):
            self.assertEqual(read()['laser_offset'], dict(x=.925, y=.0355, yaw=-.0188))
