"""Run stationary to try explicit fixed-frame detection. Never dispatches a route."""
from agv_base_driver.obstacle_control import ObstacleClient


def main():
    with ObstacleClient(mode='fixed_example').open(channels=['suspended143'], monitor=True) as detection:
        input('仅悬空143开启；停稳并按回车结束：')
        print(detection.status())


if __name__ == '__main__': main()
