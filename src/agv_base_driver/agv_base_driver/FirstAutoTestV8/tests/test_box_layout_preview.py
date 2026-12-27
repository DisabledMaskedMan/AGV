"""Synthetic rigid poses: no scans, controller or ROS connection needed."""
import math
from dataclasses import replace
import unittest

from FirstAutoTestV8.core.models import CarriageScanResult
from FirstAutoTestV8.diagnostics.compare_box_layouts import (
    POINTS, centered_tasks, compare, front_geometry, local_xy,
    foot_geometry, foot_clearances, clearance_status, layout_status,
)


def fake_scan(x=0., y=0., theta=0., width=2.14):
    c, s = math.cos(theta), math.sin(theta)
    walls = dict(front=[c, s, -c*x-s*y], side=[-s, c, s*x-c*y])
    return CarriageScanResult((x, y, theta), 4.25, width, theta,
                              (0., 0., 0.), (x, y), walls)


class BoxLayoutPreview(unittest.TestCase):
    def test_signed_offsets_and_all_poses(self):
        for theta in [-179, -91, -25, 0, 1, 30, 90, 180]:
            for x, y in [(0., 0.), (-17.98, -5.1), (.2, -.2), (-.2, .2)]:
                for width in (2.05, 2.10, 2.14, 2.18):
                    scan = fake_scan(x, y, math.radians(theta), width)
                    a, _ = compare(scan)
                    b = centered_tasks(scan, a, {"前后偏移": .8, "笼车地脚外宽": .98, "地脚距中线间隙_cm": 4})
                    base, mid, right = front_geometry(scan)
                    self.assertAlmostEqual(math.dist(mid, base), width/2)
                    self.assertAlmostEqual(math.dist(mid, right), width/2)
                    actual = local_xy(scan, b[0].point_20)
                    self.assertAlmostEqual(actual[0], .8)
                    self.assertAlmostEqual(actual[1], width/2-.53)
                    delta = [b[0].point_20[i] - a[0].point_20[i] for i in (0, 1)]
                    for ta, tb in zip(a, b):
                        for k in (15, *POINTS):
                            pa, pb = (getattr(t, f"point_{k}") for t in (ta, tb))
                            if pa is None:
                                self.assertIsNone(pb)
                                continue
                            for i in (0, 1):
                                self.assertAlmostEqual(pb[i]-pa[i], delta[i])
                            self.assertEqual(pa[2], pb[2])

    def test_independent_config_and_width_bias(self):
        scan = fake_scan(-9, 7, 1.3)
        a, _ = compare(scan)
        b = centered_tasks(scan, a, {"前后偏移": .91, "笼车地脚外宽": .70, "地脚距中线间隙_cm": 5})
        x, y = local_xy(scan, b[0].point_20)
        self.assertAlmostEqual(x, .91)
        self.assertAlmostEqual(y, .67)
        narrow = replace(scan, carriage_width=scan.carriage_width-.025)
        self.assertAlmostEqual(math.dist(front_geometry(scan)[1], front_geometry(narrow)[1]), .0125)
        self.assertAlmostEqual(math.dist(compare(narrow)[1][0].point_20[:2],
                                         compare(scan)[1][0].point_20[:2]), .0125)

    def test_invalid_width(self):
        for width in (0., -1., float("nan")):
            with self.assertRaises(ValueError):
                front_geometry(fake_scan(width=width))


    def test_clearance_table_and_rigid_layout(self):
        for w, first, fifth, state in [
            (2.05, .5, -1.5, "不可用"), (2.08, 2, 0, "不可用"),
            (2.10, 3, 1, "注意"), (2.116, 3.8, 1.8, "注意"),
            (2.14, 5, 3, "侧墙间隙达标"), (2.18, 7, 5, "侧墙间隙达标"),
            (2.20, 8, 6, "侧墙间隙达标"),
        ]:
            scan = fake_scan(-17., 5., -2.8, w)
            a, _ = compare(scan)
            tasks = centered_tasks(scan, a, {"前后偏移": .8, "笼车地脚外宽": .98,
                                             "地脚距中线间隙_cm": 4.})
            rows = foot_clearances(scan, tasks, .98)
            self.assertAlmostEqual(rows[0][0]*100, first)
            self.assertAlmostEqual(rows[4][0]*100, fifth)
            self.assertAlmostEqual(rows[0][1]+rows[1][0]-w, .045)
            self.assertAlmostEqual(w/2-rows[0][0]-.98, .04)
            self.assertTrue(layout_status(rows, w).startswith(state))
            self.assertEqual(clearance_status(.03), "侧墙间隙达标")
            if w == 2.08:
                self.assertEqual(rows[4][0], 0.)
            for task, dx, dy in zip(tasks, (0,0,1.34,1.34,2.66,2.66),
                                     (0,1.025,0,1.025,-.02,1.00)):
                x, y = local_xy(scan, task.point_20)
                self.assertAlmostEqual(x, .8+dx)
                self.assertAlmostEqual(y, w/2-.53+dy)

    def test_invalid_foot_dimensions(self):
        for width, gap in [(0, 4), (-1, 4), (float("nan"), 4), (.98, -1), (.98, float("inf"))]:
            with self.assertRaises(ValueError):
                foot_geometry({"笼车地脚外宽": width, "地脚距中线间隙_cm": gap})
