# SPDX-License-Identifier: Apache-2.0
# Adapted from f1tenth_benchmarks 9b24294.
import math
import numpy as np
from scipy.interpolate import BSpline
from .overtaking.reference_lookup import get_reference_lookup


def sample_candidate_xy(geometry, path, length_m, step_m=.02, *, reference_lookup=None, reference_cache=None):
    """Sample an analytic candidate, or use its recorded polyline."""
    if not np.isfinite([length_m, step_m]).all() or min(length_m, step_m) <= 0:
        raise ValueError('invalid candidate sampling settings')
    spec = path.get('spline')
    if spec is not None:
        spline = BSpline(spec['knots'], spec['coefficients'], spec['degree'], extrapolate=False)
        origin = float(spec.get('source_s_origin', path.get('reference_s_origin', math.nan)))
        if not math.isfinite(origin) or spline.t[spline.k] > 0 or spline.t[-spline.k-1] < length_m:
            raise ValueError('invalid candidate spline domain')
        cache_key = (origin, float(length_m), float(step_m)) if reference_cache is not None else None
        cached = reference_cache.get(cache_key) if cache_key is not None else None
        if cached is not None:
            distance, xy, normal = cached
        else:
            distance = np.linspace(0., length_m, max(2, math.ceil(length_m / step_m)) + 1)
            lookup = reference_lookup if reference_lookup is not None else get_reference_lookup(geometry)
            sample_fn = lookup.sample if lookup is not None else geometry.curve.sample
            xy, tangent, _, _ = sample_fn(origin + distance)
            normal = np.column_stack((-tangent[:, 1], tangent[:, 0]))
            if cache_key is not None:
                reference_cache[cache_key] = (distance, xy, normal)
        points = xy + spline(distance)[:, None] * normal
    else:
        points = np.array([[p['x'], p['y']] for p in path.get('points', [])], dtype=float)
    if points.ndim != 2 or points.shape[1] != 2 or len(points) < 3 or not np.isfinite(points).all():
        raise ValueError('candidate requires at least three finite XY points')
    return points
