"""Explicit geometry backend. No automatic fallback, no vehicle interfaces."""
import contextvars
import functools
import hashlib
import math
import sys
import sysconfig
from pathlib import Path
from types import SimpleNamespace
import numpy as np

_selected = contextvars.ContextVar('head_geometry_backend', default='python')
API_VERSION = 2


class ComputeError(RuntimeError):
    """A selected native backend failed: propagate to the existing stop path."""


def resolve(backend=None):
    backend = _selected.get() if backend is None else backend
    if backend not in ('python', 'cpp'):
        raise ValueError('compute_backend must be python or cpp')
    return backend


@functools.lru_cache(maxsize=1)
def native():
    try:
        from . import _native
        if _native.API_VERSION != API_VERSION:
            raise RuntimeError('extension API version mismatch')
        source=Path(__file__).parent/'native/kernels.cpp'
        expected='head-cpp-v2-'+hashlib.sha256(source.read_bytes()).hexdigest()[:16]
        if _native.BUILD_VERSION != expected:
            raise RuntimeError('extension does not match deployed C++ source; rebuild required')
        for name in ('hypotheses','refine_candidates','startup_candidates','evaluate','voxel','scan',
                     'scan_records','roi_records','transform','projection_stats','score_pairs','tls'):
            if not callable(getattr(_native,name,None)):
                raise RuntimeError('extension kernel missing: '+name)
        # Exercise computation before any hardware action, not just import.
        output = _native.voxel(np.array([[1., 2.], [1., 2.]]), .01)
        if output.shape != (1, 2) or not np.array_equal(output, [[1., 2.]]):
            raise RuntimeError('extension self-check failed')
        return _native
    except Exception as exc:
        suffix = sysconfig.get_config_var('EXT_SUFFIX') or ''
        found = sorted(p.name for p in Path(__file__).parent.glob('_native*.so'))
        detail = ('; interpreter=%s (Python %s.%s), required=_native%s; found=%s. '
                  'Use /usr/bin/python3 for the board Python 3.12 extension; '
                  'or explicitly select --compute-backend python. No automatic fallback.' %
                  (sys.executable, sys.version_info.major, sys.version_info.minor, suffix, found))
        raise ComputeError('C++ geometry unavailable: '+str(exc)+detail) from exc


def preflight(backend):
    backend = resolve(backend)
    return {'backend': backend, 'build_version': native().BUILD_VERSION if backend == 'cpp' else 'python-reference',
            'api_version': API_VERSION}


def call(name, *args):
    try:
        return getattr(native(), name)(*args)
    except ComputeError:
        raise
    except Exception as exc:
        raise ComputeError('C++ geometry '+name+' failed: '+str(exc)) from exc


def side_candidates(points, cfg):
    pairs = np.random.default_rng(0).integers(0, len(points), size=(cfg['iterations'], 2))
    cosine = math.cos(math.radians(cfg['axis_tolerance_deg']))
    normals, offsets, counts = call('hypotheses', points, pairs, cfg['fit_threshold_m'], cosine,
                                    False, np.array([1., 0.]))
    result = call('refine_candidates', points, normals, np.asarray(offsets), np.argsort(-np.asarray(counts)),
                  cfg['fit_threshold_m'], cfg['min_inliers'], cfg['min_coverage_m'], cosine, False,
                  np.array([1., 0.]), np.array([0., 1.]), cfg['max_rms_m'])
    return [SimpleNamespace(**{k: np.asarray(v) if k in ('normal', 'direction') else v
                               for k, v in c.items()}) for c in result['candidates']]


def front_candidates(p, cfg, axis, lateral, diag):
    ids = np.linspace(0, len(p)-1, min(len(p), cfg['max_seed_points']), dtype=int)
    i, j = np.triu_indices(len(ids), 1)
    pairs = np.column_stack((ids[i], ids[j]))
    cosine = math.cos(math.radians(cfg['angle_tolerance_deg']))
    normals, offsets, counts = call('hypotheses', p, pairs, cfg['fit_threshold_m'], cosine, True, axis)
    diag['hypothesis_count'] = len(offsets)
    from .front_diagnostics import WallDistanceError
    if not offsets:
        raise WallDistanceError('front_direction_rejected')
    result = call('refine_candidates', p, normals, np.asarray(offsets), np.argsort(-np.asarray(counts)),
                  cfg['fit_threshold_m'], cfg['min_points'], cfg['min_coverage_m'], cosine, True,
                  axis, lateral, cfg['max_rms_m'])
    if result['error']:
        raise WallDistanceError(result['error'])
    candidates = [dict(normal=np.asarray(c['normal']), distance=-c['d'], work=c['support_points'],
                       rms=c['rms'], coverage=c['coverage'],
                       angle=math.acos(float(np.clip(np.asarray(c['normal'])@axis, -1, 1))))
                  for c in result['candidates']]
    return candidates, result['refined_count']


def install_startup(backend, *, main_module=None):
    """Install only inside the existing isolated startup worker / offline tests.

    Returns restoration callback for offline comparison. Production never calls
    this in the motion process, and never writes to the legacy package.
    """
    info = preflight(backend)
    if info['backend'] == 'python':
        return lambda: None
    from .bootstrap import legacy_path
    legacy_path()
    from FirstAutoTestV8.core import carriage_model as core
    from FirstAutoTestV8 import main as imported_main, lidar
    main = main_module if main_module is not None else imported_main
    saved = []
    def replace(module, name, fn):
        saved.append((module, name, getattr(module, name)))
        setattr(module, name, fn)

    def lines(points, *, threshold, iterations, min_inliers, min_coverage, max_candidates,
              random_seed, expected_axis=None, expected_tolerance=None):
        points = np.asarray(points, dtype=float)
        if len(points) < 2:
            return []
        rng = np.random.default_rng(random_seed)
        # Exactly the old sequence: batched integers/choice(replace=True) differ.
        pairs = np.asarray([rng.choice(len(points), 2, replace=False) for _ in range(int(iterations))])
        constrained = expected_axis is not None and expected_tolerance is not None
        result = call('startup_candidates', points, pairs, threshold, min_inliers, min_coverage,
                      max_candidates, np.asarray(expected_axis if constrained else (1., 0.)),
                      float(expected_tolerance or 0.), constrained)
        return [core._Line(np.asarray(c['normal']), c['d'], np.asarray(c['direction']),
                           c['inliers'], c['coverage'], c['support_points']) for c in result]

    def refine(points):
        line = call('tls', np.asarray(points, dtype=float))
        return np.asarray(line['normal']), line['d'], np.asarray(line['direction'])

    def evaluate(points, front_left, yaw, length, width, threshold):
        return call('evaluate', np.asarray(points, dtype=float), np.asarray(front_left, dtype=float),
                    float(yaw), float(length), float(width), float(threshold))

    def voxel(points, voxel_size_m):
        return call('voxel', np.asarray(points, dtype=float), float(voxel_size_m))

    def scan_to_xy(data):
        from FirstAutoTestV8.config import CONFIG
        rows = call('scan_records', np.asarray(data, dtype=float), float(CONFIG['angle_start']),
                    float(CONFIG['increment']), float(CONFIG['range_min']), float(CONFIG['range_max']))
        return [dict(index=int(r[0]), angle=r[1], range=r[2], x=r[3], y=r[4]) for r in rows.tolist()]

    def scan_records(data):
        from FirstAutoTestV8.config import CONFIG
        return call('scan_records', np.asarray(data, dtype=float), float(CONFIG['angle_start']),
                    float(CONFIG['increment']), float(CONFIG['range_min']), float(CONFIG['range_max']))

    def roi_points(rows, amin, amax, rmin, rmax):
        selected=call('roi_records', rows, amin, amax, rmin, rmax)
        return [dict(index=int(r[0]), angle=r[1], range=r[2], x=r[3], y=r[4]) for r in selected.tolist()]

    def transform(points_xy, *, pose, roll, pitch, extrinsic, **slope):
        # Same rotations in the same order; translation/extrinsics applied once.
        points=np.asarray(points_xy,dtype=float)
        if points.ndim!=2 or points.shape[1]!=2 or not np.isfinite(points).all():
            raise ValueError('scan points must be finite (N,2)')
        values=[float(extrinsic[k]) for k in ('x','y','yaw')]
        position=[float(pose[k]) for k in ('x','y','yaw')]
        if not all(math.isfinite(v) for v in (*values,*position,roll,pitch)):
            raise ValueError('nonfinite scan transform')
        laser=core._rotation_matrix(0.,0.,values[2])
        level=core._rotation_matrix(float(roll),float(pitch),0.)
        height=0.
        if slope:
            height=float(slope['laser_height_m'])
            if not math.isfinite(height) or height<=0:
                raise ValueError('invalid laser height')
            reference_roll,reference_pitch=float(slope['reference_roll']),float(slope['reference_pitch'])
            if not math.isfinite(reference_roll) or not math.isfinite(reference_pitch):
                raise ValueError('nonfinite slope reference')
            reference=core._rotation_matrix(reference_roll,reference_pitch,0.)
            level=level@reference.T
        return call('transform',points,laser,level,np.array([values[0],values[1],height]),np.array(position))

    def restore():
        for module, name, fn in reversed(saved):
            setattr(module, name, fn)
    try:
        for name, fn in (('_line_candidates', lines), ('_refine_line', refine), ('_evaluate', evaluate),
                         ('voxel_downsample', voxel), ('scan_points_to_map',transform),
                         ('scan_points_to_map_slope',transform)):
            replace(core, name, fn)
            if hasattr(main, name):
                replace(main, name, fn)
        replace(lidar, 'scan_to_xy', scan_to_xy)
        replace(main, 'scan_to_xy', scan_to_xy)
        # The replacement is scoped to the caller's worker or scan. It is
        # restored on setup failures as well as after a completed scan.
        import types
        from .startup_scan import _scan_carriage_fixed_model
        namespace=dict(main.__dict__,native_scan_records=scan_records,native_roi_points=roi_points)
        bound=types.FunctionType(_scan_carriage_fixed_model.__code__,namespace,
                                 _scan_carriage_fixed_model.__name__)
        bound.__kwdefaults__=_scan_carriage_fixed_model.__kwdefaults__
        replace(main,'_scan_carriage_fixed_model',bound)
    except BaseException:
        restore()
        raise
    return restore
