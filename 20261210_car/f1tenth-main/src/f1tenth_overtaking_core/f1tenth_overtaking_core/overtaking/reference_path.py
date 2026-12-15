# SPDX-License-Identifier: Apache-2.0
# Adapted from f1tenth_benchmarks 9b24294.
"""C3 reference-path schema, distinct from actual-state matched trajectories.

A reference may be offset from the vehicle. It must be identically d=0 with
an independently checked origin and first point. No footprint/dynamics claim.
"""
import math
import numpy as np

REFERENCE_PATH = 'reference_centerline'
STATE_PATH = 'state_matched_trajectory'


def reference_spline_valid(path, length):
    try:
        spline = path['spline']
        coefficients = np.asarray(spline['coefficients'], float)
        knots = np.asarray(spline['knots'], float)
        return bool(path['candidate_id'] == 3 and path.get('path_type') == REFERENCE_PATH
            and spline['degree'] == 5 and coefficients.shape == (6,)
            and knots.shape == (12,) and np.isfinite(coefficients).all() and np.isfinite(knots).all()
            and np.all(coefficients == 0.) and np.array_equal(knots, [0.]*6+[length]*6)
            and path['requested_target_d'] == 0. and path['reference_d'] == 0.
            and np.isfinite(path['reference_s_origin']))
    except (KeyError, TypeError, ValueError):
        return False


def _matching_static_frenet(geometry, source_frenet, source_pose):
    """Return a reusable tracker Frenet result only when it matches static `to_frenet`.

    `FrenetTracker.update` emits `selection_mode` in {'global_initialization',
    'continuity'} and sets `static_projection_matches=True` when and only when
    the accepted projection is mathematically identical to a fresh static
    `geometry.to_frenet(source_pose[:2], yaw=source_pose[2])` call (closest
    candidate with no static ambiguity).
    """
    if (not isinstance(source_frenet, dict)
            or source_frenet.get('valid') is not True
            or source_frenet.get('selection_mode') not in ('global_initialization', 'continuity')
            or source_frenet.get('static_projection_matches') is not True
            or source_frenet.get('geometry_id') != getattr(geometry, 'geometry_id', None)
            or 'to_frenet' in getattr(geometry, '__dict__', {})):
        return None
    xy = source_frenet.get('xy')
    yaw = source_frenet.get('yaw')
    if (not isinstance(xy, (list, tuple)) or len(xy) != 2 or yaw is None
            or float(xy[0]) != float(source_pose[0]) or float(xy[1]) != float(source_pose[1])):
        return None
    # `FrenetTracker.update` normalizes yaw via `adapt_pose` into [-pi, pi),
    # which can differ from raw yaw by 2*pi multiples or ~1e-16 rad.
    yaw_diff = (float(yaw) - float(source_pose[2]) + math.pi) % (2.0 * math.pi) - math.pi
    if not math.isfinite(yaw_diff) or abs(yaw_diff) > 1e-12:
        return None
    for key in ('s_wrapped', 'd', 'e_psi', 'jacobian'):
        val = source_frenet.get(key)
        if val is None or not math.isfinite(float(val)):
            return None
    return source_frenet


def check_reference_path(geometry, path, source_pose, length, max_lateral_error=None, max_heading_error=None, *,
                         reference_lookup=None, source_frenet=None):
    if not reference_spline_valid(path, length) or path.get('geometry_id') != geometry.geometry_id:
        return dict(valid=False, reason='invalid_reference_path_contract')
    try:
        projection = _matching_static_frenet(geometry, source_frenet, source_pose)
        if projection is None:
            projection = geometry.to_frenet(source_pose[:2], yaw=source_pose[2])
        if not projection['valid']:
            return dict(valid=False, reason='invalid_reference_source')
        origin = float(path['reference_s_origin'])
        if geometry.distance_s(origin, projection['s_wrapped']) > 1e-6:
            return dict(valid=False, reason='reference_origin_mismatch')
        if reference_lookup is None:
            from .reference_lookup import get_reference_lookup
            reference_lookup = get_reference_lookup(geometry)
        reference = reference_lookup.reference(origin) if reference_lookup is not None else geometry.reference(origin)
        first = path['points'][0]
        position_error = math.hypot(first['x']-reference['xy'][0], first['y']-reference['xy'][1])
        heading_error = (first['yaw']-reference['psi']+math.pi) % (2*math.pi)-math.pi
        valid = bool(np.isfinite([position_error, heading_error]).all()
                     and position_error <= 1e-7 and abs(heading_error) <= 1e-7)
        reason = None if valid else 'reference_point_mismatch'
        if valid and ((max_lateral_error is not None and abs(projection['d']) > max_lateral_error) or
                      (max_heading_error is not None and abs(projection['e_psi']) > max_heading_error)):
            valid, reason = False, 'reference_tracking_envelope_exceeded'
        return dict(valid=valid, reason=reason,
            reference_start_position_error_m=position_error,
            reference_start_heading_error_rad=heading_error,
            tracking_lateral_error_m=float(projection['d']),
            tracking_heading_error_rad=float(projection['e_psi']))
    except (KeyError, IndexError, TypeError, ValueError):
        return dict(valid=False, reason='invalid_reference_path_contract')
