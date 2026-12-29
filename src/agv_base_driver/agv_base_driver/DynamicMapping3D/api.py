"""Synchronous head-lidar mapping API. Importing it opens no device."""
from pathlib import Path
import uuid

from .head_lidar.service import MappingOperationError, MappingResult, run_operation


def _load_config(config_path):
    from .head_lidar.config import load
    source = (Path(config_path).resolve() if config_path is not None else
              Path(__file__).resolve().parent/'head_lidar/config.example.json')
    return load(str(source)), str(source)


_UNSET = object()


def create_local_map(config_path=None, *, runs_dir=None, on_progress=None, plan_six=False,
                     local_plan_mode='saved_map_scan', confirm_segments=False,
                     expected_global_map=_UNSET):
    """Align, map the selected route, save and initialize; optionally scan the saved map."""
    try:
        cfg, source = _load_config(config_path)
    except Exception as exc:
        raise MappingOperationError('create-map', '<session not created>', exc) from exc
    directory = Path(runs_dir).resolve() if runs_dir else Path(cfg['session']).resolve().parent/'batches'
    cfg['session'] = str(directory/uuid.uuid4().hex/'session.json')
    cfg['plan_six'] = bool(plan_six)
    if local_plan_mode not in ('saved_map_scan','saved_map_registration','mapping_scan'):
        raise ValueError('local_plan_mode must be saved_map_scan, saved_map_registration or mapping_scan')
    cfg['local_plan_mode'] = local_plan_mode
    if expected_global_map is not _UNSET:
        if expected_global_map is not None and (not isinstance(expected_global_map, str) or not expected_global_map.strip()):
            raise ValueError('expected_global_map must be a non-empty map name or None')
        cfg['expected_global_map_override'] = expected_global_map.strip() if isinstance(expected_global_map, str) else None
    options = {}
    if confirm_segments:
        options['confirm'] = lambda text: input('[段间确认] '+text+'；回车继续：')
    return run_operation(cfg, 'create-map', config_path=source, switch_after_save=True,
                         on_progress=on_progress, **options)


def _resume(batch, config_path):
    if isinstance(batch, MappingResult):
        path, expected = batch.session_path, batch.batch_id
        source = config_path if config_path is not None else batch.config_path
    elif isinstance(batch, (str, Path)):
        path, expected, source = str(batch), None, config_path
    else:
        raise TypeError('batch must be a MappingResult or session path')
    cfg, source = _load_config(source)
    cfg['session'] = str(Path(path).resolve())
    return cfg, source, expected


def restore_global(batch, *, config_path=None, on_progress=None):
    """Read the present local pose and initialize the batch's original global map."""
    try:
        cfg, source, expected = _resume(batch, config_path)
    except Exception as exc:
        raise MappingOperationError('restore-global', getattr(batch, 'session_path', batch), exc) from exc
    return run_operation(cfg, 'restore-global', config_path=source, expected_batch_id=expected,
                         on_progress=on_progress)


def cleanup_local_map(batch, *, global_localization_confirmed=False, config_path=None, on_progress=None):
    """Delete this batch's local map only after external global-localization confirmation."""
    try:
        cfg, source, expected = _resume(batch, config_path)
    except Exception as exc:
        raise MappingOperationError('delete-map', getattr(batch, 'session_path', batch), exc) from exc
    return run_operation(cfg, 'delete-map', config_path=source, expected_batch_id=expected,
                         global_localization_confirmed=global_localization_confirmed,
                         on_progress=on_progress)


__all__ = ['create_local_map', 'restore_global', 'cleanup_local_map', 'MappingResult', 'MappingOperationError']
