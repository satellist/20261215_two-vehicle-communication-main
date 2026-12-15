# SPDX-License-Identifier: Apache-2.0
# Adapted from f1tenth_benchmarks 9b24294.
"""Exact Numba-compiled Pure Pursuit nearest-point and overtaking rollout kernels.

Pure-Python paths remain intact as fallback whenever Numba is unavailable or
when unit tests inject mock controllers/maps.
"""
import math

import numpy as np

from ..runtime import numba_cache_enabled

try:
    from numba import njit as _njit
except ImportError:  # pragma: no cover - pure Python fallback
    _njit = None

_NUMBA_CACHE = numba_cache_enabled()

from .dynamic_models import pid, vehicle_dynamics_st
if _njit is not None:
    @_njit(cache=_NUMBA_CACHE)
    def _integrate_vehicle(state, control, params, timestep, substeps):
        dt = timestep / substeps
        for _ in range(substeps):
            state = state + dt * vehicle_dynamics_st(state, control, *params)
        return state

from ..collision.discs import _points_intersect_occupied_numba


# Issue/termination status codes returned by _rollout_kernel
ISSUE_NONE = 0
ISSUE_PAIR = 1
ISSUE_WALL = 2
ISSUE_LOOKAHEAD = 3

ISSUE_NAMES = {
    ISSUE_NONE: None,
    ISSUE_PAIR: 'predicted_pair_clearance',
    ISSUE_WALL: 'predicted_wall_clearance',
    ISSUE_LOOKAHEAD: 'lookahead_unavailable',
}


if _njit is not None and _points_intersect_occupied_numba is not None:
    @_njit(cache=_NUMBA_CACHE)
    def nearest_on_path_numba(px, py, path, diffs, l2s):
        """Zero-allocation exact match to nearest_point_on_trajectory_py2."""
        best_i = 0
        best_t = 0.0
        best_dist = math.inf
        best_x = path[0, 0]
        best_y = path[0, 1]
        n = diffs.shape[0]
        for i in range(n):
            dx_s = diffs[i, 0]
            dy_s = diffs[i, 1]
            t = ((px - path[i, 0]) * dx_s + (py - path[i, 1]) * dy_s) / l2s[i]
            if t < 0.0:
                t = 0.0
            elif t > 1.0:
                t = 1.0
            proj_x = path[i, 0] + t * dx_s
            proj_y = path[i, 1] + t * dy_s
            ex = px - proj_x
            ey = py - proj_y
            dist = math.sqrt(ex * ex + ey * ey)
            if dist < best_dist:
                best_dist = dist
                best_i = i
                best_t = t
                best_x = proj_x
                best_y = proj_y
        return best_x, best_y, best_dist, best_t, best_i

    @_njit(cache=_NUMBA_CACHE)
    def _first_circle_hit_open_numba(px, py, radius, path, diffs, l2s, start_i, start_t):
        """Exact match to first_point_on_trajectory_intersecting_circle + OpenCandidatePP fallback."""
        r2 = radius * radius
        n_seg = diffs.shape[0]
        # Primary loop matching GlobalPurePursuit.first_point_on_trajectory_intersecting_circle
        for i in range(start_i, n_seg):
            sx = path[i, 0]
            sy = path[i, 1]
            vx = path[i + 1, 0] + 1e-6 - sx
            vy = path[i + 1, 1] + 1e-6 - sy
            a = vx * vx + vy * vy
            if a == 0.0:
                continue
            b = 2.0 * (vx * (sx - px) + vy * (sy - py))
            c = sx * sx + sy * sy + px * px + py * py - 2.0 * (sx * px + sy * py) - r2
            disc = b * b - 4.0 * a * c
            if disc < 0.0:
                continue
            sdisc = math.sqrt(disc)
            t1 = (-b - sdisc) / (2.0 * a)
            t2 = (-b + sdisc) / (2.0 * a)
            if i == start_i:
                if 0.0 <= t1 <= 1.0 and t1 >= start_t:
                    return True, sx + t1 * vx, sy + t1 * vy
                if 0.0 <= t2 <= 1.0 and t2 >= start_t:
                    return True, sx + t2 * vx, sy + t2 * vy
            else:
                if 0.0 <= t1 <= 1.0:
                    return True, sx + t1 * vx, sy + t1 * vy
                if 0.0 <= t2 <= 1.0:
                    return True, sx + t2 * vx, sy + t2 * vy

        # Exact fallback matching OpenCandidatePP.plan (no +1e-6 vertex gap)
        for i in range(start_i, n_seg):
            dx_p = path[i, 0] - px
            dy_p = path[i, 1] - py
            vx = diffs[i, 0]
            vy = diffs[i, 1]
            lsq = l2s[i]
            dot = dx_p * vx + dy_p * vy
            disc = dot * dot - lsq * (dx_p * dx_p + dy_p * dy_p - r2)
            if disc < 0.0:
                continue
            sdisc = math.sqrt(disc)
            low = start_t if i == start_i else 0.0
            r0 = (-dot - sdisc) / lsq
            if low - 1e-10 <= r0 <= 1.0 + 1e-10:
                clamped = 0.0 if r0 < 0.0 else (1.0 if r0 > 1.0 else r0)
                return True, path[i, 0] + clamped * vx, path[i, 1] + clamped * vy
            r1 = (-dot + sdisc) / lsq
            if low - 1e-10 <= r1 <= 1.0 + 1e-10:
                clamped = 0.0 if r1 < 0.0 else (1.0 if r1 > 1.0 else r1)
                return True, path[i, 0] + clamped * vx, path[i, 1] + clamped * vy

        return False, 0.0, 0.0

    @_njit(cache=_NUMBA_CACHE)
    def rollout_kernel_numba(
        state0,
        steer_buf0,
        steer_buf_size,
        held_steer,
        speed,
        path,
        diffs,
        l2s,
        wheelbase,
        max_steer,
        la_const,
        la_slope,
        lead_centres,
        times,
        sample_steps,
        physics_tick0,
        steer_ticks,
        time_step,
        integration_substeps,
        model_params,
        sv_max,
        a_max,
        v_max,
        v_min,
        body_length,
        body_radius,
        pair_margin,
        wall_radius,
        occ_occupied,
        occ_origin,
        occ_rot,
        occ_res,
    ):
        state = state0.copy()
        buf = np.zeros(steer_buf_size, dtype=np.float64)
        buf_len = steer_buf0.shape[0]
        for k in range(buf_len):
            buf[k] = steer_buf0[k]

        _, _, _, first_frac, first_idx = nearest_on_path_numba(
            state[0], state[1], path, diffs, l2s
        )
        steer = held_steer
        minimum = math.inf
        first_issue = ISSUE_NONE
        first_issue_t = 0.0
        termination = ISSUE_NONE
        checked_start_idx = -1
        checked_end_idx = -1
        checked_count = 0
        last_t = times[0]

        d_off = body_length / 3.0
        two_r = 2.0 * body_radius
        two_pi = 2.0 * math.pi
        ox = occ_origin[0]
        oy = occ_origin[1]
        r00 = occ_rot[0, 0]
        r01 = occ_rot[0, 1]
        r10 = occ_rot[1, 0]
        r11 = occ_rot[1, 1]

        centres = np.empty((3, 2), dtype=np.float64)
        local_pts = np.empty((3, 2), dtype=np.float64)
        control = np.empty(2, dtype=np.float64)

        n_times = times.shape[0]
        for i in range(n_times):
            t = times[i]
            last_t = t
            if i > 0:
                aborted = False
                for substep in range(sample_steps):
                    tick = (i - 1) * sample_steps + substep
                    if (physics_tick0 + tick) % steer_ticks == 0:
                        px = state[0]
                        py = state[1]
                        yaw = state[4]
                        _, _, _, frac, idx = nearest_on_path_numba(px, py, path, diffs, l2s)
                        v_pos = state[3] if state[3] > 0.0 else 0.0
                        radius = la_const + v_pos * la_slope
                        found, tx, ty = _first_circle_hit_open_numba(
                            px, py, radius, path, diffs, l2s, idx, frac
                        )
                        if not found:
                            if first_issue == ISSUE_NONE:
                                first_issue = ISSUE_LOOKAHEAD
                                first_issue_t = t
                            termination = ISSUE_LOOKAHEAD
                            aborted = True
                            break
                        ld = math.hypot(tx - px, ty - py)
                        waypoint_y = math.sin(-yaw) * (tx - px) + math.cos(-yaw) * (ty - py)
                        if abs(waypoint_y) < 1e-6:
                            raw_steer = 0.0
                        else:
                            raw_steer = math.atan(wheelbase * (2.0 * waypoint_y / (ld * ld)))
                        if raw_steer > max_steer:
                            steer = max_steer
                        elif raw_steer < -max_steer:
                            steer = -max_steer
                        else:
                            steer = raw_steer

                    # Exact steering delay FIFO matching DynamicsSimulator.update_pose
                    if buf_len < steer_buf_size:
                        delayed_steer = 0.0
                        for k in range(buf_len, 0, -1):
                            buf[k] = buf[k - 1]
                        buf[0] = steer
                        buf_len += 1
                    else:
                        delayed_steer = buf[steer_buf_size - 1]
                        for k in range(steer_buf_size - 1, 0, -1):
                            buf[k] = buf[k - 1]
                        buf[0] = steer

                    accl, sv = pid(speed, delayed_steer, state[3], state[2], sv_max, a_max, v_max, v_min)
                    control[0] = sv
                    control[1] = accl
                    if integration_substeps == 1:
                        state = state + time_step * vehicle_dynamics_st(state, control, *model_params)
                    else:
                        state = _integrate_vehicle(state, control, model_params, time_step, integration_substeps)

                    if state[4] > two_pi:
                        state[4] -= two_pi
                    elif state[4] < 0.0:
                        state[4] += two_pi
                if aborted:
                    break

            # Three-disc centres for current predicted ego pose
            px = state[0]
            py = state[1]
            cy = math.cos(state[4])
            sy = math.sin(state[4])
            centres[0, 0] = px - d_off * cy
            centres[0, 1] = py - d_off * sy
            centres[1, 0] = px
            centres[1, 1] = py
            centres[2, 0] = px + d_off * cy
            centres[2, 1] = py + d_off * sy

            min_pair_d = math.inf
            for a in range(3):
                ax = centres[a, 0]
                ay = centres[a, 1]
                for b in range(3):
                    d = math.hypot(ax - lead_centres[i, b, 0], ay - lead_centres[i, b, 1])
                    if d < min_pair_d:
                        min_pair_d = d
            clearance = min_pair_d - two_r
            if clearance < minimum:
                minimum = clearance

            if first_issue == ISSUE_NONE:
                if clearance <= pair_margin:
                    first_issue = ISSUE_PAIR
                    first_issue_t = t
                else:
                    for a in range(3):
                        lx = centres[a, 0] - ox
                        ly = centres[a, 1] - oy
                        local_pts[a, 0] = lx * r00 + ly * r10
                        local_pts[a, 1] = lx * r01 + ly * r11
                    if _points_intersect_occupied_numba(local_pts, occ_occupied, occ_res, wall_radius):
                        first_issue = ISSUE_WALL
                        first_issue_t = t

            if checked_start_idx < 0:
                checked_start_idx = i
            checked_end_idx = i
            checked_count += 1

        _, _, _, final_frac, final_idx = nearest_on_path_numba(
            state[0], state[1], path, diffs, l2s
        )
        return (
            first_issue,
            first_issue_t,
            minimum,
            checked_start_idx,
            checked_end_idx,
            checked_count,
            termination,
            last_t,
            first_frac,
            first_idx,
            final_frac,
            final_idx,
        )
else:
    nearest_on_path_numba = None
    rollout_kernel_numba = None
