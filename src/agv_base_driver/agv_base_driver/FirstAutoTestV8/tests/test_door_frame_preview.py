"""Geometry and display checks, independent of a controller or ROS."""
from dataclasses import replace
import math
import copy
from FirstAutoTestV8.core.box_geometry import centered_tasks, local_xy, rear_reference
import unittest
import unicodedata
import numpy as np

from FirstAutoTestV8.core.door_frame_preview import measure, local_frames, plan_diagnostics
from FirstAutoTestV8.core.box_clearance_preview import format_clearance_preview
from FirstAutoTestV8.diagnostics.compare_box_layouts import compare
from FirstAutoTestV8.tests.test_box_layout_preview import fake_scan
from FirstAutoTestV8.tests.test_box_clearance_preview import CFG, gap_rows


def points(scan, left, right):
    blocks = []
    for side, inset in enumerate((left, right)):
        if inset is None:
            continue
        depth = np.linspace(-.13, -.01, 20)
        y = np.linspace(0., inset, len(depth))
        blocks.append(np.column_stack((scan.carriage_length+depth,
                                       scan.carriage_width-y if side else y)))
    blocks.append([[scan.carriage_length, .19]])  # unconnected spike
    return np.vstack(blocks)


class DoorFrameTest(unittest.TestCase):
    def setUp(self):
        self.scan = fake_scan(-7., 3., 1.15, 2.10)
        self.tasks, _ = compare(self.scan)

    def test_asymmetric_single_and_flush_jambs(self):
        for a, b, expected in ((.08,.02,2.), (.06,.05,1.99), (0.,.10,2.), (0.,0.,2.10)):
            with self.subTest(a=a, b=b):
                door = measure(self.scan, [points(self.scan,a,b) for _ in range(5)])
                self.assertAlmostEqual(door['left_m'],a)
                self.assertAlmostEqual(door['right_m'],b)
                self.assertAlmostEqual(door['opening_m'],expected)

    def test_independent_consensus_and_missing_side(self):
        frames=[points(self.scan, a, b) for a,b in
                [(.08,.04),(.081,.04),(.079,None),(.16,None),(.08,None)]]
        door=measure(self.scan,frames)
        self.assertAlmostEqual(door['left_m'],.08)
        self.assertIsNone(door['right_m'])
        self.assertIsNone(door['opening_m'])
        text=format_clearance_preview(self.scan,self.tasks,CFG,door=door)
        self.assertIn("门框未确认，第三排间隙按内壁估算",text)
        last=next(l for l in text.splitlines() if "[第5箱]" in l)
        self.assertEqual(gap_rows(text)[5],["1.00","4.00","9.00"])
        self.assertEqual(sum(2 if unicodedata.east_asian_width(c) in "WF" else 1 for c in last),49)
        self.assertIsNone(measure(self.scan,frames[:2])['left_m'])
        self.assertIsNone(measure(self.scan,[points(self.scan,None,None)]*5)['left_m'])
        self.assertIsNone(measure(self.scan,[points(self.scan,a,None)
                                              for a in (.02,.08,.15)])['left_m'])

    def test_only_outer_rear_fields_change(self):
        before=copy.deepcopy(self.tasks)
        def display(a,b):
            d=measure(self.scan,[points(self.scan,a,b)]*5)
            return gap_rows(format_clearance_preview(self.scan,self.tasks,CFG,door=d))
        base, actual=display(0.,0.),display(.08,.02)
        self.assertEqual(base[:5],actual[:5])
        self.assertEqual(actual[5],["0.00","4.00","0.00"])
        self.assertEqual(base[6],actual[6])
        self.assertEqual(before,self.tasks)
        self.assertIn("门框未确认",format_clearance_preview(self.scan,self.tasks,CFG))

    def test_dedup_and_acceptance(self):
        frames=[dict(laser=dict(scan=[1000,1000,i],laserOffset=(0.,0.,0.),
                                angle_start=0.,increment=.01),pose=dict(x=n,y=0.,yaw=.2))
                for n,i in enumerate((5,5,7,8,9))]
        clouds=list(local_frames(self.scan,frames,dict(accepted_frame_indices=[0,1,2,3])))
        self.assertEqual(len(clouds),3)
        self.assertEqual(len(list(local_frames(self.scan,frames,dict(successful_frame_count=4)))),0)

    def test_batch_source(self):
        plan=dict(source=dict(diagnostics={"n":1}),mapping_scan=dict(scan_diagnostics={"n":2}),
                  saved_map_scan=dict(scan_diagnostics={"n":3}))
        for i, mode in enumerate(("saved_map_registration","mapping_scan","saved_map_scan"),1):
            self.assertEqual(plan_diagnostics(dict(plan,mode=mode)),{"n":i})
        self.assertIsNone(plan_diagnostics(dict(plan,mode="saved_map_scan",saved_map_scan={})))


    def test_rear_reference_switch_and_rigid_points(self):
        cases = [(0.,0.,False),(.005,.008,False),(.01999,.01,False),
                 (.02,0.,True),(.05,.05,True),(.0856,.029,True),
                 (0.,.06,True),(.03,None,False),(None,None,False)]
        for angle in (0., .72, -1.55, 3.12):
            scan = fake_scan(-5.,13.,angle,2.116)
            original, _ = compare(scan)
            # Keep the no-door baseline on the same fixture offsets as the door cases.
            base = centered_tasks(scan, original, CFG)
            for left,right,enabled in cases:
                door = dict(length_m=scan.carriage_length,width_m=scan.carriage_width,
                            left_m=left,right_m=right)
                ref = rear_reference(scan,CFG,door)
                self.assertEqual(enabled,ref.use_door)
                tasks = centered_tasks(scan,original,CFG,rear=ref)
                self.assertEqual(tasks[:4],base[:4])
                if not enabled:
                    self.assertEqual(tasks,base)
                    continue
                y5 = scan.carriage_width/2 + (left-right)/2 - .51
                self.assertAlmostEqual(local_xy(scan,tasks[4].point_20)[1],y5)
                self.assertAlmostEqual(local_xy(scan,tasks[5].point_20)[1],y5+1.02)
                delta = y5-local_xy(scan,base[4].point_20)[1]
                for i in (4,5):
                    for k in (15,16,17,18,20):
                        a,b = [getattr(seq[i],f"point_{k}") for seq in (base,tasks)]
                        if a is None:
                            self.assertIsNone(b)
                            continue
                        x,y = local_xy(scan,a)
                        u,v = local_xy(scan,b)
                        self.assertAlmostEqual(x,u)
                        self.assertAlmostEqual(v-y,delta)
                        self.assertEqual(a[2],b[2])

    def test_independent_parameters_and_spacing(self):
        s = self.scan
        d = measure(s,[points(s,.08,.02)]*5)
        cfg = dict(CFG, 第5箱地脚距门框中线间隙_cm=3., 门框突出判定阈值_cm=8.)
        tasks = list(self.tasks)
        x,y,a = tasks[5].point_20
        tasks[5] = replace(tasks[5],point_20=(x-.01*math.sin(a),y+.01*math.cos(a),a))
        text = format_clearance_preview(s,tasks,cfg,door=d)
        self.assertIn("门框中线偏移：+3.00 cm",text)
        self.assertIn("第5箱地脚距门框中线：3.00 cm",text)
        self.assertEqual(gap_rows(text)[5],["-1.00","5.00","0.00"])
        cfg["门框突出判定阈值_cm"]=9.
        self.assertFalse(rear_reference(s,cfg,d).use_door)
        for bad in (None,dict(d,left_m=float('nan')),dict(d,width_m=2.7),dict(d,right_m=-.05)):
            self.assertIn("门框未确认",format_clearance_preview(s,tasks,CFG,door=bad))
