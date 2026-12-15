# SPDX-License-Identifier: Apache-2.0
# Adapted from f1tenth_benchmarks 9b24294.
"""Phase 2 selection using time-aligned rollouts and ordered preferences."""

from time import perf_counter

import numpy as np

from .native_option_summary_v1 import guard_option_summary
from .reference_lookup import get_reference_lookup
from ..collision.discs import ThreeDiscBody


def _lead_centres_for_poses(body, poses):
    """Vectorized three-disc centres for real ThreeDiscBody, fallback for test mocks."""
    if isinstance(body, ThreeDiscBody) and 'centres' not in body.__dict__:
        poses = np.asarray(poses, dtype=np.float64)
        offsets = np.array([-body.length / 3.0, 0.0, body.length / 3.0], dtype=np.float64)
        headings = np.column_stack((np.cos(poses[:, 2]), np.sin(poses[:, 2])))
        return np.ascontiguousarray(
            poses[:, None, :2] + offsets[None, :, None] * headings[:, None, :],
            dtype=np.float64,
        )
    return [body.centres(pose) for pose in poses]


class CurveSpeedLimit:
    """Periodic speed ceiling that reserves braking distance before bends."""

    def __init__(self, curve, cruise_speed, measured_bend_caps=(), reference_lookup=None):
        self.length = curve.L
        self.s = np.linspace(0., curve.L, int(np.ceil(curve.L / .05)), endpoint=False)
        sample_fn = reference_lookup.sample if reference_lookup is not None else curve.sample
        self.curvature = np.abs(sample_fn(self.s)[3])
        self._s_ext = np.r_[self.s[-1] - self.length, self.s, self.s[0] + self.length]
        self._kappa_ext = np.r_[self.curvature[-1], self.curvature, self.curvature[0]]
        self.cruise_speed = cruise_speed
        self.lateral_accel_mps2 = 3.5
        self.braking_mps2 = 1.5
        self.preview_m = 8.
        self.measured_bend_caps = measured_bend_caps
        self.distances = np.linspace(0., self.preview_m, 81)

    def at(self, s):
        sites = (s + self.distances) % self.length
        kappa = np.interp(sites, self._s_ext, self._kappa_ext)
        corner_speed_sq = self.lateral_accel_mps2 / np.maximum(kappa, 1e-6)
        for start, end, speed in self.measured_bend_caps:
            corner_speed_sq[(sites >= start) & (sites <= end)] = speed**2
        # Reserve the distance travelled during one planning step before braking.
        brake_distance = np.maximum(0., self.distances - .1 * self.cruise_speed)
        braking_ceiling_sq = corner_speed_sq + 2 * self.braking_mps2 * brake_distance
        return min(self.cruise_speed, float(np.sqrt(braking_ceiling_sq.min())))


class OvertakingSelector:
    """Filter predicted wall and pair conflicts before ranking candidate/speed pairs."""

    def __init__(self, geometry, controller, cruise_speed, *, rollout, body, timestep, pair_clearance, wall_clearance, confirm_pass=False, curve_speed_control=False, measured_bend_caps=(), option_summary=None,
                 cost_policy=None, cost_domain=None, cost_source_context=None, reference_lookup=None):
        self.geometry = geometry
        self.reference_lookup = reference_lookup if reference_lookup is not None else get_reference_lookup(geometry)
        self.rollout = rollout
        self.controller = controller
        self.cruise_speed = cruise_speed
        self.confirm_pass = confirm_pass
        self.speed_limit = (CurveSpeedLimit(geometry.curve, cruise_speed, measured_bend_caps,
                                            reference_lookup=self.reference_lookup)
                            if curve_speed_control else None)
        self.body = body
        self.dt = timestep
        self.sample_steps = max(1, round(.05 / self.dt))
        self.sample_dt = self.sample_steps * self.dt
        self.max_horizon = 2.
        self.pair_margin = pair_clearance + .04
        self.wall_margin = wall_clearance + .02
        self.follow_gap = 1.15
        self.return_gap = 1.0
        self.option_summary = option_summary = guard_option_summary(option_summary)
        if option_summary is not None:
            option_summary.bind_model(sample_dt_s=self.sample_dt, body_radius_m=self.body.radius,
                pair_threshold_m=self.pair_margin, wall_threshold_m=self.wall_margin)
        self.cost_policy = cost_policy
        self.cost_domain = cost_domain
        self.cost_source_context = dict(cost_source_context) if cost_source_context is not None else None
        self._weighted = None
        if cost_policy is not None:
            from . import fast_cost_selector_v1 as weighted
            if not isinstance(cost_policy, weighted.WeightedFastCostPolicyV1):
                raise ValueError('explicit weighted policy required')
            cost_policy.validate()
            if self.option_summary is None or self.cost_source_context is None:
                raise ValueError('weighted selection requires a guarded observer and source context')
            self._weighted = weighted
        self.reset()

    def reset(self):
        self._cost_previous_execution = None
        self._last_selected_pp = None
        self.held_steering = 0.
        self.side = None
        self.mode = 'cruise'
        self.retry_after_s = 0.
        self.completed_passes = 0
        self.pending_side = None
        self.pending_steps = 0

    def record_cost_execution(self, selection):
        """Called only after Env successfully completes the native physical step.

        IDs retain a side/slot preference, never an old path or old score.
        All current geometry/PP identities must pass the ordinary Adapter again.
        """
        self._cost_previous_execution = None
        if (self.cost_policy is None or not selection or selection.get('executed_mode') != 'pass'
                or selection.get('cost_fallback')):
            return
        for pool in selection.get('pools', []):
            pool['hysteresis_executed'] = bool(pool.get('hysteresis_held') and not pool.get('outer_guard_override'))
        selection['hysteresis_executed'] = any(p['hysteresis_executed'] for p in selection.get('pools', []))
        cid = selection.get('executed_candidate_id')
        if cid not in (1,2,4,5) or selection.get('cost_fallback'):
            return
        for pool in selection.get('pools', []):
            returned = pool.get('pool_returned_option') or {}
            if (not pool.get('outer_guard_override') and not pool.get('cost_fallback')
                    and returned.get('candidate_id') == cid
                    and returned.get('target_speed_mps') == selection.get('executed_target_speed')
                    and any(row.get('evaluation_complete') is True and row.get('candidate_id') == cid
                            for row in pool.get('ranking', []))):
                self._cost_previous_execution = dict(candidate_id=cid, source=dict(selection['source']))
                break

    def _cost_incumbent(self, source, paths):
        previous = self._cost_previous_execution
        # Consume history: a new recommendation alone cannot arm the next step.
        self._cost_previous_execution = None
        if previous is None or self.mode != 'pass' or self.side is None:
            return None
        old = previous['source']; cid = previous['candidate_id']
        if any(source.get(k) is None or source.get(k) != old.get(k)
               for k in ('run_id','map_id','geometry_id','geometry_revision','frame_id')):
            return None
        if (type(source.get('source_control_step')) is not int
                or source['source_control_step'] != old.get('source_control_step', -2) + 1
                or not isinstance(source.get('source_sim_time_s'), (int,float))
                or not source['source_sim_time_s'] > old.get('source_sim_time_s', float('inf'))):
            return None
        path = paths.get(cid, {})
        if (cid not in ((1,2) if self.side < 0 else (4,5))
                or path.get('path_type') != 'state_matched_trajectory'):
            return None
        return cid

    def try_raceline(self, raceline, ego, lead):
        """Approve the optimized reference with the usual time-aligned body checks."""
        started = perf_counter()
        self._last_selected_pp = None
        gap = lead['delta_s_unwrapped_m']
        pp, ceiling = raceline.local_plan(ego['pose'], gap)
        times = np.arange(17) * self.sample_dt
        poses, lead_rate = self._predict_lead(lead, times)
        lead_centres = _lead_centres_for_poses(self.body, poses)
        summary = self.option_summary
        group = summary.begin_group('raceline', times, poses, lead_rate) if summary is not None else None
        segment_m = np.sqrt(pp.l2s)
        path_s = np.r_[0., np.cumsum(segment_m)]
        options = []
        for speed in (ceiling, .85 * ceiling, .70 * ceiling):
            if summary is not None:
                summary.begin_option(group, None, speed, reference='raceline')
            result = self._rollout(pp, speed, lead_centres, lead_rate, times, path_s=path_s)
            if summary is not None:
                summary.finish_option(result)
            options.append(dict(candidate_id=None, reference='raceline', target_speed_mps=speed, **result))
            if result['safe']:
                self.mode = 'raceline'
                return pp, speed, options, dict(
                    mode='raceline', side=None, completed_passes=self.completed_passes,
                    local_track_gap_m=gap, cruise_speed_ceiling_mps=ceiling,
                    pair_threshold_m=self.pair_margin, wall_threshold_m=self.wall_margin,
                    lead_s_rate_mps=lead_rate, lead_prediction_poses=poses.tolist(),
                    sample_dt_s=self.sample_dt, horizon_s=float(times[-1]),
                    wall_time_s=perf_counter()-started)
        return None, None, options, None

    def plan_policy(self, lead, ego=None):
        if self.side is not None and (self.mode == 'return' or lead['delta_s_unwrapped_m'] <= -self.return_gap):
            return 'centerline_return'
        if self.speed_limit is not None and self.side is None and ego is not None:
            frenet = ego['frenet']
            if abs(frenet['d']) > .15 or abs(frenet['e_psi']) > .30:
                return 'centerline_return'
        return 'reference_centerline'

    def _predict_lead(self, state, times):
        frenet = state['frenet']
        rate = max(0., state['speed_mps'] * np.cos(frenet['e_psi']) / frenet['jacobian'])
        sample_fn = self.reference_lookup.sample if self.reference_lookup is not None else self.geometry.curve.sample
        xy, tangent, heading, _ = sample_fn(frenet['s_wrapped'] + rate * times)
        normal = np.column_stack((-tangent[:, 1], tangent[:, 0]))
        yaw = heading + frenet['e_psi'] * np.maximum(1. - times / .3, 0.)
        poses = np.column_stack((xy + frenet['d'] * normal, yaw))
        poses[0] = state['pose']
        return poses, rate

    def _rollout(self, pp, speed, lead_centres, lead_rate, times, path_s=None):
        return self.rollout(pp, speed, lead_centres, lead_rate, times, path_s,
                            held_steering=self.held_steering)

    def __call__(self, plan_event, ego, lead, *, pass_start_allowed=True, native_option_prefix=()):
        started = perf_counter()
        self._last_selected_pp = None
        config = self.controller.config
        cruise_speed = self.cruise_speed if self.speed_limit is None else self.speed_limit.at(ego['frenet']['s_wrapped'])
        # An open PP path needs room beyond the last predicted ego position.
        max_speed = max(cruise_speed, ego['speed_mps'])
        reserve = .30 if self.speed_limit is not None else .15
        usable_path = config.lookahead_m - self.controller.lookahead(max_speed) - reserve
        horizon = min(self.max_horizon, usable_path / max_speed)
        times = np.arange(max(1, int(horizon / self.sample_dt)) + 1) * self.sample_dt
        poses, lead_rate = self._predict_lead(lead, times)
        lead_centres = _lead_centres_for_poses(self.body, poses)
        summary = self.option_summary
        group = summary.begin_group('candidates', times, poses, lead_rate) if summary is not None else None
        paths = {p['candidate_id']: p for p in plan_event['paths']}
        options = []
        controllers = {}
        reference_cache = {}
        use_ref_cache = (getattr(self.controller, '_supports_reference_cache', False)
                         and 'pursuit' not in getattr(self.controller, '__dict__', {}))
        cost_enabled = self.cost_policy is not None
        if cost_enabled:
            if self._weighted is None:
                from . import fast_cost_selector_v1 as weighted
                self._weighted = weighted
            try:
                source = dict(self.cost_source_context or {}, source_control_step=ego.get('control_step'),
                    source_sim_time_s=ego.get('sim_time_s'), source_pose=list(ego.get('pose', [])),
                    plan_id=plan_event.get('plan_id'))
            except (TypeError, ValueError):
                source = dict(source_control_step=ego.get('control_step'),plan_id=plan_event.get('plan_id'))
            incumbent = self._cost_incumbent(source, paths)
            cost_pools = []
            cost_tokens = {}
            native_rollout_s = 0.

        def evaluate(candidate_id, speed, require_lane_room=False):
            nonlocal native_rollout_s
            path = paths[candidate_id]
            result = dict(candidate_id=candidate_id, target_speed_mps=speed, safe=False)
            if summary is not None:
                summary.begin_option(group, candidate_id, speed, path_type=path.get('path_type'))
            if not path['sampled_valid'] or not path.get('footprint_sampled_valid'):
                result.update(reason='static_rejection', static_reason=path['reason'])
            elif require_lane_room and abs(path['target_d_m'] - lead['frenet']['d']) <= (
                    2 * self.body.radius + self.pair_margin):
                result.update(reason='insufficient_lateral_room')
            else:
                try:
                    if candidate_id not in controllers:
                        controllers[candidate_id] = (
                            self.controller.pursuit(path, reference_cache=reference_cache)
                            if use_ref_cache else self.controller.pursuit(path))
                    pp = controllers[candidate_id]
                except ValueError as exc:
                    result.update(reason='invalid_tracking_path', static_reason=str(exc))
                else:
                    if cost_enabled:
                        rollout_started = perf_counter()
                        try:
                            result.update(self._rollout(pp, speed, lead_centres, lead_rate, times))
                        finally:
                            native_rollout_s += perf_counter() - rollout_started
                    else:
                        result.update(self._rollout(pp, speed, lead_centres, lead_rate, times))
                    if (require_lane_room and self.confirm_pass and result['safe']
                            and result['relative_s_progress_m'] <= .05):
                        result.update(safe=False, reason='insufficient_pass_progress')
            if summary is not None:
                token = summary.finish_option(result)
                if cost_enabled:
                    cost_tokens[id(result)] = token
            options.append(result)
            return result

        def best_side(ids, speed, require_lane_room=False):
            nonlocal incumbent
            first_option = len(options) if cost_enabled else 0
            if cost_enabled:
                namespace = group.get('prediction_group_id') if isinstance(group,dict) else None
                pool_id = (namespace or ('unavailable-source:' + str(summary.sequence))) + ':pool:' + str(len(cost_pools))
                summary.begin_pool(pool_id)
            safe = [opt for i in ids if (opt := evaluate(i, speed, require_lane_room))['safe']]
            if not safe:
                native_choice = None
            else:
                clearance = max(opt['min_pair_clearance_m'] for opt in safe)
                comparable = [opt for opt in safe if opt['min_pair_clearance_m'] >= clearance - .015]
                native_choice = max(comparable, key=lambda opt: (opt['relative_s_progress_m'], -abs(opt['candidate_id']-3)))
            if not cost_enabled:
                return native_choice
            # Scope contains exactly this actual best_side call, never all source options.
            native_pool = options[first_option:]
            tokens = [cost_tokens.get(id(option)) for option in native_pool]
            enriched = []
            for option, token in zip(native_pool, tokens):
                enriched.append(dict(option, evaluation_id=getattr(token, 'evaluation_id', None),
                    option_index=getattr(token, 'option_index', None)))
            native_identity = next((record for option, record in zip(native_pool, enriched)
                                    if option is native_choice), None)
            cost_started = perf_counter()
            try:
                trace = self._weighted.evaluate_completed_pool_v1(summary, tokens, source, plan_event,
                    list(native_option_prefix) + options, enriched, self.cost_policy,
                    self.cost_domain, pool_id, native_identity,
                    previous_executed_candidate_id=incumbent if not require_lane_room else None)
                returned = trace['pool_returned_option']
                chosen = (native_choice if trace['cost_fallback'] else
                    next((option for option, record in zip(native_pool, enriched)
                          if returned is not None and record['evaluation_id'] == returned['evaluation_id']
                          and option['safe'] is True), None))
                if returned is not None and chosen is None:
                    raise ValueError('weighted result outside native safe pool')
            except Exception as error:
                trace = self._weighted.native_fallback_result(enriched, native_identity, source, pool_id,
                    'cost_exception:' + type(error).__name__, self.cost_policy)
                trace.update(feature_rows=[], native_options=enriched,
                    timing=dict(cost_total_s=perf_counter()-cost_started))
                chosen = native_choice
            trace.update(require_lane_room=require_lane_room, target_speed_mps=speed,
                         candidate_order=list(ids))
            summary.end_pool()
            cost_pools.append(trace)
            if trace['cost_fallback']:
                incumbent = None
            return chosen

        def safe_follow(speed, ceiling):
            speeds = sorted({speed, min(speed, ceiling), .5 * min(speed, ceiling)}, reverse=True)
            for target in speeds:
                if target < cruise_speed:
                    option = evaluate(3, target)
                    if option['safe']:
                        return option
            return None

        gap = lead['delta_s_unwrapped_m']
        now = ego['sim_time_s']
        follow_speed = float(np.clip(lead['speed_mps'] + .7 * (gap - self.follow_gap), 0., cruise_speed))
        # Once ahead, slow down only if a safe continuation demands it. Slowing
        # to the old lead's speed as a rule would invite it to catch up again.
        side_speed = follow_speed if gap >= 0. else min(cruise_speed, lead['speed_mps'])
        selected = None
        mode = 'yield'
        side_available = False
        if self.side is not None:
            if self.plan_policy(lead) == 'centerline_return':
                centre = evaluate(3, cruise_speed)
                if centre['safe']:
                    selected, mode = centre, 'return'
                    if (gap <= -self.return_gap and abs(ego['frenet']['d']) < .06
                            and abs(ego['frenet']['e_psi']) < .15):
                        self.side, mode = None, 'cruise'
                        self.completed_passes += 1
            if selected is None:
                same_side = (2, 1) if self.side < 0 else (4, 5)
                selected = best_side(same_side, cruise_speed)
                if selected is None and side_speed < cruise_speed:
                    selected = best_side(same_side, side_speed)
                if selected is not None:
                    mode = 'pass'
                elif gap > 0.:
                    # When a lane closes before passing, try a checked return
                    # behind the lead instead of holding the side indefinitely.
                    retreat_speed = min(follow_speed, lead['speed_mps'])
                    retreat = safe_follow(retreat_speed, retreat_speed)
                    if retreat is not None:
                        selected, mode = retreat, 'follow'
                        self.side = None
                        self.retry_after_s = now + 2.
        else:
            cruise = evaluate(3, cruise_speed)
            hold_gap = self.mode == 'follow' and gap < self.follow_gap + .25 and follow_speed < cruise_speed
            if self.confirm_pass and gap < 0.:
                hold_gap = False
            if cruise['safe'] and not hold_gap:
                selected, mode = cruise, 'cruise'
            elif (pass_start_allowed and cruise['reason'] == 'predicted_pair_clearance' and gap > 0.
                  and lead_rate < cruise_speed and now >= self.retry_after_s):
                sides = (2, 4, 1, 5)
                selected = best_side(sides, cruise_speed, require_lane_room=True)
                if selected is None and follow_speed < cruise_speed:
                    selected = best_side(sides, follow_speed, require_lane_room=True)
                if selected is not None:
                    side_available = True
                    side = -1 if selected['candidate_id'] < 3 else 1
                    if self.confirm_pass and self.mode == 'follow':
                        self.pending_steps = self.pending_steps + 1 if side == self.pending_side else 1
                        self.pending_side = side
                        if self.pending_steps < 3:
                            selected = None
                    if selected is not None:
                        self.side, mode = side, 'pass'
            if selected is None:
                if self.confirm_pass and gap < 0.:
                    selected = safe_follow(.85 * cruise_speed, .75 * cruise_speed)
                    if selected is not None:
                        mode = 'pace'
                else:
                    selected = safe_follow(follow_speed, lead['speed_mps'])
                    if selected is not None:
                        mode = 'follow'

        if mode != 'follow' or not side_available:
            self.pending_side, self.pending_steps = None, 0
        self.mode = mode
        cid = selected['candidate_id'] if selected else None
        speed = selected['target_speed_mps'] if selected else 0.
        self._last_selected_pp = (
            (plan_event.get('plan_id'), cid, controllers[cid])
            if cid is not None and cid in controllers else None
        )
        output = dict(selected_candidate_id=cid, selected_path=paths.get(cid), target_speed_mps=speed,
                    selection_reason=mode, costs=dict(options=options), decision=dict(
                        mode=mode, side=self.side, completed_passes=self.completed_passes,
                        pending_side=self.pending_side, pending_steps=self.pending_steps,
                        cruise_speed_ceiling_mps=cruise_speed,
                        pair_threshold_m=self.pair_margin, wall_threshold_m=self.wall_margin,
                        lead_s_rate_mps=float(lead_rate), lead_prediction_poses=poses.tolist(),
                        sample_dt_s=self.sample_dt, horizon_s=float(times[-1]),
                        wall_time_s=perf_counter()-started))
        if cost_enabled:
            output['cost_selection'] = self._weighted.finalize_selection_v1(cost_pools,
                next((p['source'] for p in cost_pools if p.get('source',{}).get('source_epoch') is not None), source),
                self.cost_policy, cid, speed, mode, pending_steps=self.pending_steps,
                native_rollout_s=native_rollout_s)
            output['cost_selection']['timing']['result_ready_s'] = perf_counter()-started
            output['decision']['wall_time_s'] = perf_counter()-started
        return output
