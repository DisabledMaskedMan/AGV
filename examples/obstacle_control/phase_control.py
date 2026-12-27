"""Caller-defined phases; this module does not infer distances or send vehicle commands."""
from agv_base_driver.obstacle_control import ObstacleClient


def run_workflow(point18, point20, map_id, loading_route, unloading_route):
    with ObstacleClient(mode='future_mode').open(channels=['cargo'], monitor=True) as detection:
        detection.bind_task(2, point18, point20, map_id, phase='pickup')
        # Explicitly enable only the head required by this route section.
        detection.set_channels({'suspended143': True})
        detection.set_phase('loading')  # lifecycle transitions require standstill
        loading_route(detection)       # caller dispatches and waits until stopped
        detection.set_channels({'suspended143': False})
        detection.set_phase('unloading')
        unloading_route(detection)
        detection.set_phase('return')
        detection.end_task()
