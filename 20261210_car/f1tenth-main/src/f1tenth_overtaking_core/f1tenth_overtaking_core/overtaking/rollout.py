# SPDX-License-Identifier: Apache-2.0
# Model integration and rollout adapted from f1tenth_benchmarks 9b24294.
"""Single-track rollout independent of the simulation environment."""

import numpy as np

from ..collision.discs import OccupancyMap, ThreeDiscBody
from ..tracking import OpenCandidatePP
from .fast_rollout import ISSUE_LOOKAHEAD, ISSUE_NAMES, ISSUE_NONE, rollout_kernel_numba
from .dynamic_models import pid, vehicle_dynamics_st


def _extract_model_params(p):
    return (
        float(p['mu']), float(p['C_Sf']), float(p['C_Sr']),
        float(p['lf']), float(p['lr']), float(p['h']),
        float(p['m']), float(p['I']),
        float(p['s_min']), float(p['s_max']),
        float(p['sv_min']), float(p['sv_max']),
        float(p['v_switch']), float(p['a_max']),
        float(p['v_min']), float(p['v_max']),
    )


class SingleTrackRolloutState:
    """Private copy of the measured or replay state and steering delay."""

    def __init__(self, params, timestep, state, steer_buffer, integration_substeps=1):
        self.params = params
        self.time_step = timestep
        if type(integration_substeps) is not int or integration_substeps < 1:
            raise ValueError('integration_substeps must be a positive integer')
        self.integration_substeps = integration_substeps
        self.state = np.array(state, dtype=float, copy=True)
        self.steer_buffer = np.array(steer_buffer, dtype=float, copy=True)
        self.steer_buffer_size = 2
        if (self.state.shape != (7,) or self.steer_buffer.ndim != 1
                or len(self.steer_buffer) > self.steer_buffer_size
                or not np.isfinite(self.state).all() or not np.isfinite(self.steer_buffer).all()):
            raise ValueError('invalid single-track rollout state')

    def update_pose(self, raw_steer, vel):
        """Advance one model step under the requested steering and speed."""
        # state is [x, y, steer_angle, vel, yaw_angle, yaw_rate, slip_angle]

        # steering delay
        steer = 0.
        if self.steer_buffer.shape[0] < self.steer_buffer_size:
            steer = 0.
            self.steer_buffer = np.append(raw_steer, self.steer_buffer)
        else:
            steer = self.steer_buffer[-1]
            self.steer_buffer = self.steer_buffer[:-1]
            self.steer_buffer = np.append(raw_steer, self.steer_buffer)

        # steering angle velocity input to steering velocity acceleration input
        accl, sv = pid(vel, steer, self.state[3], self.state[2], self.params['sv_max'], self.params['a_max'], self.params['v_max'], self.params['v_min'])

        control = np.array([sv, accl])
        model_args = _extract_model_params(self.params)
        dt = self.time_step / self.integration_substeps
        for _ in range(self.integration_substeps):
            f = vehicle_dynamics_st(self.state, control, *model_args)
            self.state = self.state + dt * f

        # bound yaw angle
        if self.state[4] > 2*np.pi:
            self.state[4] = self.state[4] - 2*np.pi
        elif self.state[4] < 0:
            self.state[4] = self.state[4] + 2*np.pi

        return self.state


class SingleTrackRollout:
    """Run the existing model and collision checks from an explicit snapshot.

    The shipped parameter set is for simulation parity. Vehicle parameters,
    steering history, yaw rate and slip state require hardware validation.
    """

    def __init__(self, controller, body, occupancy, *, params, timestep, steer_ticks,
                 pair_clearance, wall_clearance, physics_tick, state, steer_buffer,
                 integration_substeps=1):
        if type(integration_substeps) is not int or integration_substeps < 1:
            raise ValueError('integration_substeps must be a positive integer')
        self.option_summary = None
        self.controller = controller
        self.body = body
        self.occupancy = occupancy
        self.params = params
        self._model_params = _extract_model_params(params)
        self.timestep = timestep
        self.steer_ticks = steer_ticks
        self.integration_substeps = integration_substeps
        self.pair_margin = pair_clearance + .04
        self.wall_margin = wall_clearance + .02
        self.physics_tick = physics_tick
        self.state = state
        self.steer_buffer = steer_buffer
        self.sample_steps = max(1, round(.05 / timestep))

    def _can_use_numba_rollout(self, car, pp):
        if rollout_kernel_numba is None:
            return False
        if not isinstance(self.body, ThreeDiscBody) or 'centres' in self.body.__dict__:
            return False
        if not isinstance(pp, OpenCandidatePP) or 'plan' in pp.__dict__ or 'nearest' in pp.__dict__:
            return False
        if not isinstance(self.occupancy, OccupancyMap) or 'intersects' in self.occupancy.__dict__:
            return False
        if (car.steer_buffer_size < 1 or len(car.steer_buffer) > car.steer_buffer_size
                or self.integration_substeps < 1 or self.steer_ticks < 1):
            return False
        return True

    def __call__(self, pp, speed, lead_centres, lead_rate, times, path_s=None, *, held_steering):
        car = SingleTrackRolloutState(
            self.params, self.timestep, self.state, self.steer_buffer,
            integration_substeps=self.integration_substeps)
        if self._can_use_numba_rollout(car, pp):
            p = car.params
            la_const = float(self.controller.lookahead(0.))
            la_slope = float(self.controller.lookahead(1.) - la_const)
            lead_arr = np.ascontiguousarray(lead_centres, dtype=np.float64)
            times_arr = np.ascontiguousarray(times, dtype=np.float64)
            occ = self.occupancy
            (
                issue_code,
                issue_t,
                minimum,
                checked_start_idx,
                checked_end_idx,
                checked_count,
                term_code,
                last_t,
                first_frac,
                first_idx,
                final_frac,
                final_idx,
            ) = rollout_kernel_numba(
                np.ascontiguousarray(car.state, dtype=np.float64),
                np.ascontiguousarray(car.steer_buffer, dtype=np.float64),
                int(car.steer_buffer_size),
                float(held_steering),
                float(speed),
                pp.path,
                pp.diffs,
                pp.l2s,
                float(pp.wheelbase),
                float(pp.max_steer),
                la_const,
                la_slope,
                lead_arr,
                times_arr,
                int(self.sample_steps),
                int(self.physics_tick),
                int(self.steer_ticks),
                float(car.time_step),
                int(self.integration_substeps),
                self._model_params,
                float(p['sv_max']),
                float(p['a_max']),
                float(p['v_max']),
                float(p['v_min']),
                float(self.body.length),
                float(self.body.radius),
                float(self.pair_margin),
                float(self.body.radius + self.wall_margin),
                occ.occupied,
                occ.origin,
                occ.rotation,
                float(occ.resolution),
            )
            summary = self.option_summary
            if summary is not None:
                checked_start = float(times_arr[checked_start_idx]) if checked_start_idx >= 0 else None
                checked_end = float(times_arr[checked_end_idx]) if checked_end_idx >= 0 else None
                termination = 'lookahead_unavailable' if term_code == ISSUE_LOOKAHEAD else 'horizon_reached'
                summary.complete_rollout(
                    pp,
                    checked_start_s=checked_start,
                    checked_end_s=checked_end,
                    checked_sample_count=int(checked_count),
                    requested_count=len(times_arr),
                    termination_reason=termination,
                    polyline_length_m=float(path_s[-1]) if path_s is not None else None,
                )
            if path_s is None:
                s_per_segment = self.controller.config.lookahead_m / (len(pp.path) - 1)
                advance = ((final_frac + final_idx) - (first_frac + first_idx)) * s_per_segment
            else:
                advance = (
                    (path_s[final_idx] + final_frac * (path_s[final_idx + 1] - path_s[final_idx]))
                    - (path_s[first_idx] + first_frac * (path_s[first_idx + 1] - path_s[first_idx]))
                )
            relative_progress = advance - lead_rate * float(last_t)
            return dict(
                safe=issue_code == ISSUE_NONE,
                reason=ISSUE_NAMES[int(issue_code)],
                first_rejection_s=float(issue_t) if issue_code != ISSUE_NONE else None,
                min_pair_clearance_m=float(minimum),
                relative_s_progress_m=float(relative_progress),
            )

        first_index = pp.nearest(car.state[:2])[2:]
        steer = held_steering
        minimum = float('inf')
        first_issue = None
        summary = self.option_summary
        checked_start = checked_end = None
        checked_count = 0
        termination = 'horizon_reached'
        for i, t in enumerate(times):
            if i:
                try:
                    for substep in range(self.sample_steps):
                        tick = (i - 1) * self.sample_steps + substep
                        if (self.physics_tick + tick) % self.steer_ticks == 0:
                            action, _ = pp.plan(car.state[[0, 1, 4]], self.controller.lookahead(car.state[3]))
                            steer = action[0]
                        car.update_pose(steer, speed)
                except ValueError:
                    if first_issue is None:
                        first_issue = ('lookahead_unavailable', float(t))
                    if summary is not None:
                        termination = 'lookahead_unavailable'
                    break
            centres = self.body.centres(car.state[[0, 1, 4]])
            clearance = float(np.linalg.norm(centres[:, None] - lead_centres[i][None, :], axis=2).min()
                              - 2 * self.body.radius)
            minimum = min(minimum, clearance)
            if first_issue is None:
                if clearance <= self.pair_margin:
                    first_issue = ('predicted_pair_clearance', float(t))
                elif self.occupancy.intersects(centres, self.body.radius + self.wall_margin):
                    first_issue = ('predicted_wall_clearance', float(t))
            if summary is not None:
                checked_start = float(t) if checked_start is None else checked_start
                checked_end = float(t)
                checked_count += 1
        if summary is not None:
            summary.complete_rollout(pp, checked_start_s=checked_start, checked_end_s=checked_end,
                checked_sample_count=checked_count, requested_count=len(times), termination_reason=termination,
                polyline_length_m=float(path_s[-1]) if path_s is not None else None)
        final_index = pp.nearest(car.state[:2])[2:]
        if path_s is None:
            s_per_segment = self.controller.config.lookahead_m / (len(pp.path) - 1)
            advance = (sum(final_index) - sum(first_index)) * s_per_segment
        else:
            def at(projection):
                fraction, index = projection
                return path_s[index] + fraction*(path_s[index+1]-path_s[index])
            advance = at(final_index) - at(first_index)
        relative_progress = advance - lead_rate * t
        return dict(safe=first_issue is None, reason=first_issue[0] if first_issue else None,
                    first_rejection_s=first_issue[1] if first_issue else None, min_pair_clearance_m=minimum,
                    relative_s_progress_m=relative_progress)
