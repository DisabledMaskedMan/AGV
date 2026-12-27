"""Explicit operator-approved continuation preserving the original trip S.

No automatic restart: without --real this only inspects saved records.
"""
import argparse
import copy
import json
import math
from pathlib import Path
from types import SimpleNamespace

from DynamicMapping3D.head_lidar.bootstrap import legacy_path
from DynamicMapping3D.head_lidar.mapping import HeadMotionController
from DynamicMapping3D.head_lidar.motion import run_motion_test, _phase

legacy_path()
from FirstAutoTestV8.core.wheel_mapping import MappingLine, wrap


def read_reference(directory,leg='entry'):
    directory=Path(directory).resolve()
    manifest=json.loads((directory/'manifest.json').read_text())
    reference=tracking=last=None
    completed=[]
    with (directory/'timeline.jsonl').open() as stream:
        for line in stream:
            row=json.loads(line)
            if row.get('event')=='head_motion_start_reference': reference=row
            if row.get('event')=='head_mapping_state' and row.get('target_left_m') is not None: tracking=row
            if row.get('kind')=='control': last=row
            if row.get('event')=='mapping_segment_completed':
                completed.append(row['segment_name'])
    expected=[] if leg=='entry' else ['mapping_s_to_a']
    if completed!=expected:
        raise ValueError('Saved completed segments do not permit resuming '+leg)
    if not reference or not tracking or not last: raise ValueError('Missing trip references')
    return manifest,reference,tracking,last


def controller_factory(reference,tracking,last,source,leg='entry'):
    class ContinuedEntry(HeadMotionController):
        def __init__(self,*args,**kwargs):
            super().__init__(*args,**kwargs)
            self.reference_anchor=(0.,reference['front_wall_m'])
            self.side.target=tracking['target_left_m']
            self.side.width=tracking['width_m']
            self.side.acquired_progress=tracking['acquired_progress_m']
            self.side.hold_yaw=reference['wheel_origin']['yaw']
            self.side.state='WAIT_WALL'
            if leg=='exit': self.completed_legs=['mapping_s_to_a']

        def _origin(self):
            # Check current standstill using the existing origin checks, then
            # restore S rather than redefining the current parking place as S.
            current=super()._origin()
            old=last['wheel_pose']
            if (math.hypot(current['x']-old['x'],current['y']-old['y'])>.35
                    or abs(wrap(current['yaw']-old['yaw']))>math.radians(5)):
                raise RuntimeError('停车后位姿明显变化，禁止沿用原起点继续')
            self.line=MappingLine(**reference['wheel_origin'])
            self._record('operator_confirmed_'+leg+'_continuation',source_run=str(source),
                         original_wheel_origin=reference['wheel_origin'],current_pose=current,
                         original_front_wall_m=reference['front_wall_m'],
                         fixed_left_target_m=self.side.target)
            return current
    return ContinuedEntry


def run_exit_continuation(controller,prepare_startup,confirm,journal):
    """Resume an already confirmed exit; never scan, rotate or enter again."""
    _phase(controller,'STARTUP')
    controller.preflight()
    controller._open()
    controller.stop()
    controller.startup=prepare_startup()
    journal.record_event('head_motion_startup',**controller.startup)
    controller.preflight()
    _phase(controller,'RETURNING_TO_S')
    journal.update(phase='RETURNING_TO_S')
    journal.say('[退出续行] 仅继续A→原S；不预对齐、不重复进入。')
    returned=controller.run_segment('mapping_a_to_s',direction=-controller.entry)
    _phase(controller,'COMPLETED')
    journal.record_event('head_motion_exit_continuation_completed',returned=returned,
                         source_run=controller.startup.get('continuation_source_run'))
    journal.say('[完成] 已返回本趟原S前墙距离并确认停车。')
    return returned

