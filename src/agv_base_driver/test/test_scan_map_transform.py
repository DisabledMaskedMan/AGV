"""Scan mapping uses raw TABLE pose and the measured laser extrinsic."""

import math

import numpy as np
import pytest

from agv_base_driver.FirstAutoTestV8.core.carriage_model import scan_points_to_map


def transform_matrix(pose):
    cosine, sine = math.cos(pose["yaw"]), math.sin(pose["yaw"])
    return np.array([
        [cosine, -sine, pose["x"]], [sine, cosine, pose["y"]], [0.0, 0.0, 1.0],
    ])


@pytest.mark.parametrize("yaw", [0.0, math.pi / 2, math.pi - 0.001, -math.pi + 0.001])
def test_mapping_composes_table_pose_and_laser_extrinsic_without_changing_pose(yaw):
    pose = {"x": 2.0, "y": -4.0, "yaw": yaw}
    original = dict(pose)
    extrinsic = {"x": 0.94, "y": 0.02, "yaw": -0.0175}
    points = np.array([[0.0, 0.0], [3.0, 1.0], [8.0, -2.0]])
    result = scan_points_to_map(points, pose=pose, roll=0.0, pitch=0.0, extrinsic=extrinsic)
    homogeneous = np.column_stack((points, np.ones(len(points))))
    expected = (transform_matrix(pose) @ transform_matrix(extrinsic) @ homogeneous.T).T
    np.testing.assert_allclose(result, expected[:, :2], atol=1e-14)
    assert pose == original
