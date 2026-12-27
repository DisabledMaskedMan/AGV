"""Unit tests for front-wall stiffener rib reference and 76cm clearance preview."""
from dataclasses import dataclass
import unittest
from types import SimpleNamespace
import numpy as np

from FirstAutoTestV8.core.front_rib_reference import (
    measure_front_rib, effective_front_shift_m,
)
from FirstAutoTestV8.core.box_clearance_preview import format_clearance_preview


@dataclass(frozen=True)
class _DummyTask:
    box_index: int
    point_15: tuple
    point_16: tuple
    point_17: tuple
    point_18: tuple
    point_20: tuple


def _make_scan(width=2.12, length=4.2475, angle=0.0):
    return SimpleNamespace(
        front_left=(0.0, 0.0),
        carriage_width=width,
        carriage_length=length,
        carriage_angle=angle,
        point_20=(0.87, width / 2 - 0.53, angle),
    )


def _make_tasks(scan):
    w = scan.carriage_width
    y1 = w / 2 - 0.53
    offsets = [
        (0.00, 0.00), (0.00, 1.025),
        (1.34, 0.00), (1.34, 1.025),
        (2.66, -0.02), (2.66, 1.00),
    ]
    out = []
    for i, (dx, dy) in enumerate(offsets, 1):
        p20 = (0.87 + dx, y1 + dy, 0.0)
        out.append(_DummyTask(i, p20, p20, p20, p20, p20))
    return out


def _synthetic_clouds(width=2.12, length=4.24, rib_h_m=0.020, noise_m=0.0025, seed=7):
    rng = np.random.default_rng(seed)
    ys_front = np.linspace(0.05, width - 0.05, 240)
    rib_centers = np.linspace(0.26, width - 0.26, 10)
    clouds = []
    for _ in range(5):
        fx = np.zeros_like(ys_front)
        if rib_h_m > 0:
            for yc in rib_centers:
                fx += rib_h_m * np.exp(-0.5 * ((ys_front - yc) / 0.012) ** 2)
        fx += rng.normal(0.0, noise_m, len(ys_front))
        front_pts = np.column_stack((fx, ys_front))
        xs_side = np.linspace(0.25, length - 0.45, 60)
        left_pts = np.column_stack((xs_side, rng.normal(0.0, 0.002, len(xs_side))))
        right_pts = np.column_stack((xs_side, width + rng.normal(0.0, 0.002, len(xs_side))))
        clouds.append(np.vstack((front_pts, left_pts, right_pts)))
    return clouds


class FrontRibReferenceTests(unittest.TestCase):
    def test_detects_ribbed_front_wall_and_computes_net_shift(self):
        scan = _make_scan()
        clouds = _synthetic_clouds(rib_h_m=0.020, noise_m=0.002)
        info = measure_front_rib(scan, clouds)
        self.assertTrue(info["ok"])
        self.assertGreaterEqual(info["n_ribs"], 8)
        self.assertGreater(info["rib_height_mm"], 17.0)
        self.assertLess(info["rib_height_mm"], 24.0)
        self.assertGreater(info["delta_x_mm"], 14.0)
        self.assertLess(info["delta_x_mm"], 22.0)

    def test_flat_wall_zero_false_positives(self):
        scan = _make_scan()
        for seed in range(25):
            clouds = _synthetic_clouds(rib_h_m=0.0, noise_m=0.0035, seed=100 + seed)
            info = measure_front_rib(scan, clouds)
            self.assertFalse(info["ok"], f"False positive on flat wall seed={seed}")
            self.assertEqual(info["delta_x_m"], 0.0)

    def test_effective_shift_toggle_and_safety_cap(self):
        scan = _make_scan()
        diag = {"front_rib_reference": dict(ok=True, width_m=scan.carriage_width, length_m=scan.carriage_length, delta_x_m=0.018)}
        self.assertAlmostEqual(
            effective_front_shift_m(scan, {"前壁加强筋基准生效": True, "前壁加强筋最大退让_cm": 5.0}, diag),
            0.018, places=6,
        )
        self.assertEqual(
            effective_front_shift_m(scan, {"前壁加强筋基准生效": False, "前壁加强筋最大退让_cm": 5.0}, diag),
            0.0,
        )
        bad = {"front_rib_reference": dict(ok=True, width_m=scan.carriage_width, length_m=scan.carriage_length, delta_x_m=0.08)}
        self.assertEqual(
            effective_front_shift_m(scan, {"前壁加强筋基准生效": True, "前壁加强筋最大退让_cm": 5.0}, bad),
            0.0,
        )

    def test_clearance_preview_with_76cm_front_and_rib_shift(self):
        scan = _make_scan(width=2.12, length=4.2475)
        tasks = _make_tasks(scan)
        cfg = {
            "笼车外长": 1.33,
            "笼车前端距20点": 0.76,
            "笼车地脚外宽": 0.98,
            "地脚距中线间隙_cm": 4.0,
            "前后偏移": 0.87,
            "前壁加强筋基准生效": True,
            "前壁加强筋最大退让_cm": 5.0,
        }
        rib = dict(
            ok=True, n_ribs=9, rib_height_mm=18.2, delta_x_mm=16.5, delta_x_m=0.0165,
            width_m=scan.carriage_width, length_m=scan.carriage_length,
            sides_ok=True, effective_width_m=2.122,
            left={"rib_height_p85_mm": 16.5}, right={"rib_height_p85_mm": 15.3},
        )
        text = format_clearance_preview(scan, tasks, cfg, rib=rib, executing=False)
        self.assertIn("前壁加强筋：检出 9 根", text)
        self.assertIn("前端76.00/尾端57.00 cm", text)
        self.assertIn("11.00", text)
        self.assertIn("距原V0前墙 12.65 cm", text)
        self.assertIn("13.10", text)


if __name__ == "__main__":
    unittest.main()
