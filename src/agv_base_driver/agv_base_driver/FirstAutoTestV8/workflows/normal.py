"""正常完整六箱流程 canonical 入口。"""


def run(ws, tasks, **kwargs):
    from ..workflow import run_multi_box_workflow
    return run_multi_box_workflow(ws, tasks, **kwargs)


run_multi_box_workflow = run

__all__ = ["run", "run_multi_box_workflow"]
