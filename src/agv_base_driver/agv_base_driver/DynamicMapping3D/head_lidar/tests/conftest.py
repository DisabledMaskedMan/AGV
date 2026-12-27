"""Run the existing behavioral suite against either explicit backend."""
import os
import pytest


@pytest.fixture(autouse=True)
def no_raw_odometry_reads(monkeypatch):
    from FirstAutoTestV8 import table_api
    from FirstAutoTestV8.workflows import mapping_wheel
    def forbidden(*args, **kwargs):
        pytest.fail('Head-lidar path requested raw TABLE 0x60')
    monkeypatch.setattr(table_api, 'read_wheel_pose_from_ws', forbidden)
    monkeypatch.setattr(mapping_wheel, 'read_wheel_pose_from_ws', forbidden)


@pytest.fixture(autouse=True)
def selected_compute_backend(monkeypatch):
    name = os.environ.get('HEAD_TEST_BACKEND')
    if name is None:
        yield
        return
    from DynamicMapping3D.head_lidar import compute
    from DynamicMapping3D.head_lidar.config import DEFAULTS
    compute.preflight(name)
    token = compute._selected.set(name)
    monkeypatch.setitem(DEFAULTS, 'compute_backend', name)
    try:
        yield
    finally:
        compute._selected.reset(token)
