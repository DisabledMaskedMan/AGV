"""独立单箱流程 canonical 入口。"""


def run(ws, task, scan_pose, **kwargs):
    from ..workflow import run_standalone_box_workflow
    return run_standalone_box_workflow(ws, task, scan_pose, **kwargs)


run_standalone_box_workflow = run

__all__ = ["run", "run_standalone_box_workflow"]
