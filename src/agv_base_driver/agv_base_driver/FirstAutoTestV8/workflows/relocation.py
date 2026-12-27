"""历史箱位搬箱流程 canonical 入口。"""


def run(ws, cache, **kwargs):
    from ..workflow import run_box_relocation_workflow
    return run_box_relocation_workflow(ws, cache, **kwargs)


run_box_relocation_workflow = run

__all__ = ["run", "run_box_relocation_workflow"]
