"""返回车库节点56流程 canonical 入口。"""


def run(ws, **kwargs):
    from ..workflow import run_garage_return_workflow
    return run_garage_return_workflow(ws, **kwargs)


run_garage_return_workflow = run

__all__ = ["run", "run_garage_return_workflow"]
