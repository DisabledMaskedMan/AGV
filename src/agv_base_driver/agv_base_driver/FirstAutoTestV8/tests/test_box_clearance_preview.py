"""No hardware or drive calls. Check the preview at the actual confirmation boundary."""
import contextlib
import io
import math
import re
import unittest
import unicodedata
from dataclasses import replace
from unittest.mock import Mock, patch

from FirstAutoTestV8 import main
from FirstAutoTestV8.core import terminal
from FirstAutoTestV8.core.box_clearance_preview import (
    format_clearance_preview, print_clearance_preview,
)
from FirstAutoTestV8.core.six_box import SixBoxMapContext, SixBoxReturnGoals
from FirstAutoTestV8.core.manual_recovery import RecoveryCancelled
from FirstAutoTestV8.diagnostics.compare_box_layouts import compare
from FirstAutoTestV8.tests.test_box_layout_preview import fake_scan


CFG = {"笼车外长": 1.33, "笼车地脚外宽": .98, "地脚距中线间隙_cm": 4., "前后偏移": .8}


def render(w, cfg=CFG):
    scan = fake_scan(-17, 2, 2.85, w)
    tasks, _ = compare(scan)
    # Explicit flush jambs for the existing wall-only clearance fixtures.
    return format_clearance_preview(scan, tasks, cfg, door=dict(
        length_m=scan.carriage_length, width_m=w, left_m=0., right_m=0.))


def gap_rows(text):
    return [re.findall(r"-?\d+\.\d{2}", line) for line in text.splitlines()
            if line.startswith(("│", "┃")) and "↕" not in line]


class ClearancePreview(unittest.TestCase):
    def test_execution_switch_and_frozen_reference(self):
        from FirstAutoTestV8.core.box_geometry import rear_reference, layout_algorithm
        from FirstAutoTestV8.workflows.turnaround import prepare_placement_tasks
        scan = fake_scan(-17, 2, 2.85, 2.1159)
        for value in (0, 3, True, "2"):
            with self.assertRaises(ValueError):
                layout_algorithm({"六箱定位算法": value})
        for left, right in ((.0856, .029), (0., 0.), (.06, None), (.02, 0.)):
            door = dict(left_m=left, right_m=right, width_m=scan.carriage_width,
                        length_m=scan.carriage_length)
            rear = rear_reference(scan, main.CONFIG["point20_base_algorithm2"], door)
            expected = compare(scan, rear=rear)
            for mode in (1, 2):
                config = dict(main.CONFIG, 六箱定位算法=mode)
                with contextlib.redirect_stdout(io.StringIO()):
                    actual = prepare_placement_tasks(scan, wall_anchored=True,
                        planning_config=config, diagnostics={"door_frame_preview": door})
                self.assertEqual(actual, expected[mode - 1])

    def test_signed_gaps_and_columns(self):
        text = render(2.11587386)
        self.assertEqual(gap_rows(text), [
            ["13.50", "13.50"], ["3.79", "4.50", "7.29"], ["1.00", "1.00"],
            ["3.79", "4.50", "7.29"], ["-1.00", "-1.00"],
            ["1.79", "4.00", "9.79"], ["12.50", "12.50"]])
        lines = [line for line in text.splitlines() if line.startswith(("│", "┃"))]
        self.assertEqual(len(lines), 13)
        for line in lines:
            self.assertEqual(sum(2 if unicodedata.east_asian_width(c) in "WF" else 1
                                 for c in line), 49)

    def test_numeric_only(self):
        for text in [render(2.05), render(2.08), render(2.14),
                     render(2.30, dict(CFG, 笼车地脚外宽=1.03))]:
            for marker in ("\033", "不可用", "提醒", "警告", "最小间隙", "正常", "重叠", "-0.00"):
                self.assertNotIn(marker, text)
        self.assertEqual(gap_rows(render(2.05))[5][0], "-1.50")
        self.assertEqual(gap_rows(render(2.08))[5][0], "0.00")
        self.assertEqual(gap_rows(render(2.30, dict(CFG, 笼车地脚外宽=1.03)))[1][1], "-0.50")

    def test_length_and_independent_columns(self):
        scan = fake_scan(-17, 2, math.pi/2)
        tasks, _ = compare(scan)
        tasks = list(tasks)
        x, y, yaw = tasks[5].point_20
        tasks[5] = replace(tasks[5], point_20=(x,y+.025,yaw))
        rows = gap_rows(format_clearance_preview(scan, tasks, CFG))
        self.assertEqual(rows[4], ["-1.00", "1.50"])
        self.assertEqual(rows[6], ["12.50", "10.00"])
        rows = gap_rows(render(2.14, dict(CFG, 笼车外长=1.34)))
        self.assertEqual(rows[0], ["13.00"]*2)
        self.assertEqual(rows[2], ["0.00"]*2)
        self.assertEqual(rows[4], ["-2.00"]*2)
        self.assertEqual(rows[6], ["12.00"]*2)

    def test_missing_data(self):
        scan = fake_scan()
        tasks, _ = compare(scan)
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            for bad in (replace(scan, front_left=None), replace(scan, carriage_width=0.),
                        replace(scan, carriage_length=float("nan"))):
                print_clearance_preview(bad, tasks, main.CONFIG)
            for key in ("observed_length_m", "observed_side_distance_m"):
                print_clearance_preview(scan, tasks, main.CONFIG, diagnostics={key: None})
            with patch.object(main, "scan_carriage", side_effect=ValueError("no scan")):
                with self.assertRaisesRegex(ValueError, "no scan"):
                    main._scan_six_for_preview(None)
        self.assertEqual(out.getvalue().count("无法计算"), 6)
        self.assertNotIn("[第1箱]", out.getvalue())
        for length in (0., float("nan"), -1.):
            with self.assertRaises(ValueError):
                render(2.14, dict(CFG, 笼车外长=length))

    def test_pipeline_no_rescan_or_motion(self):
        ctx = SixBoxMapContext()
        goals = SixBoxReturnGoals(ctx, ((0., 0., 0.),)*5)
        for level in ("core", "debug"):
            out = io.StringIO()
            with (terminal.six_box_console(True,level), contextlib.redirect_stdout(out),
                  patch.object(main, "scan_carriage", return_value=fake_scan(width=2.116)) as scan,
                  patch.object(main, "ensure_fork_at_handoff_before_scan"),
                  patch.object(main.runtime, "carriage_model_diagnostics", None),
                  patch.object(main, "run_selected_workflow") as execute,
                  patch("FirstAutoTestV8.core.six_box.six_box_batch_guard", contextlib.nullcontext),
                  patch("builtins.input", side_effect=["bad","q"]),
                  self.assertRaises(RecoveryCancelled)):
                main.scan_and_execute_six(None, map_context=ctx, return_goals=goals,
                    confirmation_mode="manual_turnaround", recorder=Mock(), scan_confirmed=True)
            execute.assert_not_called()
            scan.assert_called_once()
            text = out.getvalue()
            self.assertEqual(text.count("六箱间隙预览"), 1)
            self.assertLess(text.index("六箱间隙预览"), text.index("[进库点位]"))
            self.assertEqual(text.count("] 16="), 6)
