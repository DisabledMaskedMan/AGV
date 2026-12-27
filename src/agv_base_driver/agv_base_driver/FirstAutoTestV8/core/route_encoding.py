"""Wire-compatible route-node encoding without task configuration."""

def encode_route_node(
    node_id,
    pose,
    route_type,
    point_type,
    index,
    route_fork_height,
    *, action_none=6,
):
    """生成一个路线节点，路线中不执行升降叉动作。"""
    return [
        {"address": "24c", "len": 32, "type": "int32", "data": [node_id]},
        {
            "address": "260",
            "len": 16,
            "type": "float",
            "data": [
                pose[0],
                pose[1],
                pose[2],
                route_fork_height,
            ],
        },
        {
            "address": "257",
            "len": 1,
            "type": "int8",
            "data": [action_none],
        },
        {
            "address": "256",
            "len": 1,
            "type": "int8",
            "data": [point_type],
        },
        {
            "address": "253",
            "len": 1,
            "type": "int8",
            "data": [route_type],
        },
        {
            "address": "290",
            "len": 16,
            "type": "string",
            "data": [""],
        },
        {"address": "251", "len": 1, "type": "int8", "data": [index]},
    ]
