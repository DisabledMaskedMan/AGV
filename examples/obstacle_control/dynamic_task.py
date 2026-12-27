"""Integration function: supply actual final route points; caller runs its own route."""
from agv_base_driver.obstacle_control import ObstacleClient


def run_loading(*, box_index, point18, point20, map_id, execute_route_and_wait_stopped):
    with ObstacleClient(mode='camera_loading').open(channels=['cargo'], monitor=True) as detection:
        detection.bind_task(box_index, point18, point20, map_id, phase='loading')
        execute_route_and_wait_stopped(detection)
        detection.end_task()
        return detection.status()
