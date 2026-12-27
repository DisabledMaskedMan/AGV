import uuid

from DynamicMapping3D.session import is_local_map_name, local_map_name, matches_local_map, next_daily_map_name


def test_daily_names_skip_existing_3d_and_projection_names():
    name = next_daily_map_name('261116', {'261116_01', '261116_02'})
    batch = name + '_' + uuid.uuid4().hex
    assert name == '261116_03'
    assert local_map_name(batch) == name
    assert matches_local_map(name, batch)
    assert not matches_local_map('261116_04', batch)
    assert is_local_map_name(name)


def test_legacy_map_names_remain_valid():
    batch = 'd261116_' + uuid.uuid4().hex
    assert matches_local_map('dm3d_' + batch, batch)
    assert is_local_map_name('261116')
