"""Shared goal arrival wait; task-specific predicates are explicit inputs."""

def wait_until_stopped_at_goal(
    ws,
    goal,
    goal_name,
    timeout,
    *, get_status, check_hard_safety, current_pose, distance_between,
    movement_stopped, status_interval, goal_tolerance, retreat_abort_distance,
    clock, timeout_template="%d 秒内未在%s停车。",
):
    """等待到达目标，并检测接近目标后又反向离开的异常。"""
    time = clock
    STATUS_INTERVAL = status_interval
    GOAL_TOLERANCE = goal_tolerance
    RETREAT_ABORT_DISTANCE = retreat_abort_distance
    deadline = time.time() + timeout
    closest_distance = float("inf")
    entered_goal_area = False

    while time.time() < deadline:
        time.sleep(STATUS_INTERVAL)
        status = get_status(ws)
        check_hard_safety(status)

        pose = current_pose(status)
        remain = distance_between(pose, goal)
        closest_distance = min(closest_distance, remain)

        if remain <= GOAL_TOLERANCE:
            entered_goal_area = True

        print(
            "x=%.3f, y=%.3f, t=%.3f；距%s=%.3f m；"
            "movement=%s；errorcode=%s"
            % (
                pose[0],
                pose[1],
                pose[2],
                goal_name,
                remain,
                status.get("movement"),
                status.get("errorcode"),
            )
        )

        if remain <= GOAL_TOLERANCE and movement_stopped(status):
            print("车辆已到达%s并停车。" % goal_name)
            return

        if (
            entered_goal_area
            and remain > closest_distance + RETREAT_ABORT_DISTANCE
        ):
            raise RuntimeError(
                "车辆接近%s后又反向离开，已停止继续等待。"
                % goal_name
            )

    raise TimeoutError(timeout_template % (timeout, goal_name))
