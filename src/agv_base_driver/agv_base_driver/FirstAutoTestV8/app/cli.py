"""命令行/ROS/WebSocket 生命周期的薄应用入口。"""


def main(argv=None):
    from ..main import main as legacy_main

    return legacy_main(argv)


def run(websocket_url):
    from ..main import _run

    return _run(websocket_url)


def print_workflow_preflight(recorder, box_index=None):
    from ..main import print_workflow_preflight as legacy_preflight

    return legacy_preflight(recorder, box_index=box_index)


__all__ = ["main", "run", "print_workflow_preflight"]
