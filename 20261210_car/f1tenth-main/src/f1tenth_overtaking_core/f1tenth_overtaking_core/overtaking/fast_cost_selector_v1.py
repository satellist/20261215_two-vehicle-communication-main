# SPDX-License-Identifier: Apache-2.0
# Adapted from f1tenth_benchmarks 9b24294.
"""Experimental simulator side-pool selection. No simulator, IO or rollout imports."""
from dataclasses import dataclass
import math
from numbers import Real
from time import perf_counter

from .fast_cost_summary_adapter_v1 import evaluate_native_summary_fast_costs

FEATURES = ('fast_length_m', 'fast_min_clearance_shortfall_m', 'fast_native_progress_cost_m')
UNITS = ('m', 'm', 'm')
HYSTERESIS_FIELDS = ('switch_margin', 'hysteresis_applicable', 'hysteresis_held', 'hysteresis_executed',
    'previous_executed_candidate_id', 'raw_cost_winner', 'previous_candidate_current_cost',
    'new_candidate_current_cost', 'switch_improvement', 'hysteresis_reason', 'final_cost_recommendation')


def _number(value):
    return isinstance(value, Real) and not isinstance(value, bool) and math.isfinite(value)


@dataclass(frozen=True)
class WeightedFastCostPolicyV1:
    weights: tuple
    scales_m: tuple
    clearance_ref_m: float
    tie_tolerance: float = 1e-9
    switch_margin: float = 0.

    def __post_init__(self):
        # Freeze caller-owned sequences as well as the dataclass itself.
        object.__setattr__(self, 'weights', tuple(self.weights))
        object.__setattr__(self, 'scales_m', tuple(self.scales_m))
        self.validate()
        object.__setattr__(self, 'weights', tuple(float(w) for w in self.weights))
        object.__setattr__(self, 'scales_m', tuple(float(s) for s in self.scales_m))
        object.__setattr__(self, 'clearance_ref_m', float(self.clearance_ref_m))
        object.__setattr__(self, 'tie_tolerance', float(self.tie_tolerance))
        object.__setattr__(self, 'switch_margin', float(self.switch_margin))

    def validate(self):
        if (len(self.weights) != 3 or any(not _number(w) or not 0 <= w <= 1 for w in self.weights)
                or not math.isclose(sum(self.weights), 1., rel_tol=0., abs_tol=1e-9)):
            raise ValueError('weights must be three finite nonnegative values summing to one')
        if len(self.scales_m) != 3 or any(not _number(s) or s <= 0 for s in self.scales_m):
            raise ValueError('three finite positive scales required')
        if not _number(self.clearance_ref_m) or self.clearance_ref_m < 0:
            raise ValueError('finite nonnegative clearance reference required')
        if not _number(self.tie_tolerance) or self.tie_tolerance < 0:
            raise ValueError('finite nonnegative tie tolerance required')

        if not _number(self.switch_margin) or self.switch_margin < 0:
            raise ValueError('finite nonnegative switch margin required')

    def metadata(self):
        return dict(version=1, weights=list(self.weights), scales_m=list(self.scales_m),
                    clearance_ref_m=self.clearance_ref_m, tie_tolerance=self.tie_tolerance,
                    switch_margin=self.switch_margin,
                    normalization='fixed_reference_scales', experimental=True)


def _identity(option):
    if option is None:
        return None
    return {k: option.get(k) for k in ('evaluation_id', 'option_index', 'candidate_id', 'target_speed_mps')}


def _base(pool, native_choice, source, pool_id, policy):
    owned_source = dict(source) if isinstance(source, dict) else None
    if owned_source is not None and isinstance(owned_source.get('source_pose'), (list, tuple)):
        owned_source['source_pose'] = list(owned_source['source_pose'])
    safe = [o for o in pool if o.get('safe') is True]
    native = next((o for o in safe if _identity(o) == _identity(native_choice)), None)
    try:
        policy.validate()
        metadata = policy.metadata()
    except (AttributeError, TypeError, ValueError):
        metadata = None
    return dict(schema='weighted_fast_cost_selection_v1', version=1, source=owned_source,
        pool_id=pool_id, policy=metadata, selection_scope='simulator_side_pool',
        experimental_policy=True, influences_simulated_selection=True, real_vehicle_authorized=False,
        cost_selection_invoked=True, native_pool_choice=_identity(native),
        cost_pool_recommendation=None, pool_returned_option=_identity(native),
        cost_fallback=False, cost_fallback_reason=None, ranking=[], components=[], total_cost=None,
        outer_guard_override=False, outer_guard_reason=None,
        switch_margin=metadata.get('switch_margin') if metadata else None,
        hysteresis_applicable=False, hysteresis_held=False, hysteresis_executed=False,
        previous_executed_candidate_id=None, raw_cost_winner=None,
        previous_candidate_current_cost=None, new_candidate_current_cost=None,
        switch_improvement=None, hysteresis_reason='no_qualified_incumbent', final_cost_recommendation=None)


def native_fallback_result(pool, native_choice, source, pool_id, reason, policy=None):
    result = _base(pool, native_choice, source, pool_id, policy)
    result.update(cost_fallback=True, cost_fallback_reason=reason)
    return result


def select_weighted_fast_cost_v1(pool, feature_rows, policy, native_pool_choice, *, source, pool_id,
                                 contract_errors=(), previous_executed_candidate_id=None):
    """Rank only one completed native side pool; a bad safe row invalidates the pool.

    Features retain their original inspection flags. This result has a separate
    simulator-selection schema and never grants real-vehicle authorization.
    """
    result = _base(pool, native_pool_choice, source, pool_id, policy)
    result['previous_executed_candidate_id'] = previous_executed_candidate_id
    safe = [o for o in pool if o.get('safe') is True]
    def fail(reason):
        result.update(cost_fallback=True, cost_fallback_reason=reason,
                      ranking=[], components=[], total_cost=None, cost_pool_recommendation=None)
        return result
    if not safe:
        result['status'] = 'no_native_safe_options'
        return result
    if result['native_pool_choice'] is None:
        return fail('invalid_native_pool_choice')
    try:
        if not isinstance(policy, WeightedFastCostPolicyV1):
            raise ValueError('invalid policy type')
        policy.validate()
    except (ValueError, TypeError, AttributeError):
        return fail('invalid_policy')
    if contract_errors:
        return fail('input_contract:' + ','.join(str(x) for x in contract_errors))
    if (not isinstance(source, dict) or type(source.get('source_control_step')) is not int
            or source['source_control_step'] < 0 or not _number(source.get('source_sim_time_s'))
            or source['source_sim_time_s'] < 0 or source.get('frame_id') != 'map'
            or source.get('plan_id') is None
            or not isinstance(source.get('source_pose'), (list, tuple))
            or len(source['source_pose']) != 3 or not all(_number(x) for x in source['source_pose'])
            or any(not isinstance(source.get(k), str) or not source[k]
                   for k in ('run_id', 'geometry_id', 'geometry_revision', 'frame_id'))):
        return fail('missing_or_invalid_source')
    ids = [o.get('evaluation_id') for o in pool]
    if any(not isinstance(i, str) or not i for i in ids) or len(set(ids)) != len(ids):
        return fail('invalid_pool_evaluation_identity')
    by_id = {}
    for row in feature_rows:
        eid = row.get('evaluation_id')
        if eid in by_id:
            return fail('duplicate_feature_identity')
        by_id[eid] = row
    coverage = None
    scored = []
    for order, option in enumerate(pool):
        if option.get('safe') is not True:
            continue
        if option.get('reason') is not None:
            return fail('invalid_native_safe_reason')
        row = by_id.get(option['evaluation_id'])
        if row is None:
            return fail('missing_safe_candidate_features')
        if (row.get('candidate_id') != option.get('candidate_id')
                or row.get('target_speed_mps') != option.get('target_speed_mps')
                or row.get('native_safe') is not True or row.get('native_reason') != option.get('reason')
                or row.get('reference_only') is not False
                or row.get('comparison_status') != 'eligible_for_exploratory_features'
                or row.get('evaluation_complete') is not True):
            return fail('ineligible_safe_candidate:' + option['evaluation_id'])
        requested = row.get('requested_horizon_s')
        if (not _number(requested) or requested <= 0 or row.get('checked_start_s') != 0.
                or row.get('checked_horizon_s') != requested
                or not isinstance(row.get('prediction_group_id'), str)
                or not isinstance(row.get('requested_time_grid_id'), str)):
            return fail('invalid_checked_coverage')
        key = (row['prediction_group_id'], row['requested_time_grid_id'], requested)
        if coverage is None:
            coverage = key
        elif key != coverage:
            return fail('mixed_pool_group_grid_or_horizon')
        raw = [row.get(k) for k in FEATURES]
        if any(not _number(x) for x in raw):
            return fail('missing_or_nonfinite_feature')
        raw = [float(x) for x in raw]
        try:
            normalized = [float(x) / scale for x, scale in zip(raw, policy.scales_m)]
            weighted = [x * w for x, w in zip(normalized, policy.weights)]
            total = sum(weighted)
        except (OverflowError, ZeroDivisionError):
            return fail('nonfinite_score')
        if not all(math.isfinite(x) for x in normalized + weighted + [total]):
            return fail('nonfinite_score')
        scored.append(dict(**_identity(option), native_safe=True, native_reason=option.get('reason'),
            prediction_group_id=row['prediction_group_id'], requested_time_grid_id=row['requested_time_grid_id'],
            requested_horizon_s=requested, checked_horizon_s=row['checked_horizon_s'], evaluation_complete=True,
            raw_features=dict(zip(FEATURES, raw)), raw_units=dict(zip(FEATURES, UNITS)),
            normalized=dict(zip(FEATURES, normalized)), weighted=dict(zip(FEATURES, weighted)),
            total_cost=total, feature_method=dict(row.get('feature_method', {})), _order=order))
    minimum = min(row['total_cost'] for row in scored)
    ties = [row for row in scored if row['total_cost'] - minimum <= policy.tie_tolerance]
    native_eid = result['native_pool_choice']['evaluation_id']
    chosen = next((row for row in ties if row['evaluation_id'] == native_eid), min(ties, key=lambda x:x['_order']))
    # Put the deterministic epsilon-argmin first, then remaining ties in native order.
    rest_ties = sorted([row for row in ties if row is not chosen], key=lambda x:x['_order'])
    non_ties = sorted([row for row in scored if row not in ties], key=lambda x:(x['total_cost'], x['_order']))
    ranked = [chosen] + rest_ties + non_ties
    for rank, row in enumerate(ranked, 1):
        row.pop('_order')
        row.update(rank=rank, within_minimum_tolerance=row['total_cost'] - minimum <= policy.tie_tolerance)
    result['raw_cost_winner'] = _identity(chosen)
    result['previous_executed_candidate_id'] = previous_executed_candidate_id
    result['new_candidate_current_cost'] = chosen['total_cost']
    previous = next((row for row in scored if row['candidate_id'] == previous_executed_candidate_id), None)
    side_ids = {row['candidate_id'] for row in scored}
    # Only an already narrowed same-side pool can retain an incumbent. Every
    # row here has passed the current native gate, token, geometry and coverage checks.
    if previous is not None and (side_ids <= {1,2} or side_ids <= {4,5}):
        improvement = previous['total_cost'] - chosen['total_cost']
        result.update(hysteresis_applicable=True, previous_candidate_current_cost=previous['total_cost'],
                      switch_improvement=improvement)
        if chosen['candidate_id'] == previous['candidate_id']:
            result['hysteresis_reason'] = 'incumbent_is_raw_winner'
        elif chosen['total_cost'] < previous['total_cost'] - policy.switch_margin:
            result['hysteresis_reason'] = 'improvement_exceeds_margin'
        else:
            chosen = previous
            result.update(hysteresis_held=True, hysteresis_reason='improvement_not_above_margin')
    result['final_cost_recommendation'] = _identity(chosen)
    result.update(status='weighted_selection', ranking=ranked, components=ranked,
                  cost_pool_recommendation=_identity(chosen), pool_returned_option=_identity(chosen),
                  total_cost=chosen['total_cost'])
    return result


def evaluate_completed_pool_v1(guard, tokens, expected_source, plan, all_native_options, pool,
                               policy, domain, pool_id, native_choice, *, previous_executed_candidate_id=None):
    """Guarded in-decision bridge reusing the published whole-source Adapter."""
    started = perf_counter()
    view_started = started
    view = guard.completed_pool_view(tokens, expected_source)
    view_s = perf_counter() - view_started
    features_started = perf_counter()
    if view['errors']:
        features = []
        errors = view['errors']
    else:
        output = evaluate_native_summary_fast_costs(view['guarded_snapshot'], plan, all_native_options,
            expected_source=expected_source, domain=domain, clearance_ref_m=policy.clearance_ref_m)
        wanted = set(view['pool_evaluation_ids'])
        features = [row for batch in output['results'] for row in batch['options']
                    if row['evaluation_id'] in wanted]
        errors = output['adapter']['errors'] + [error for batch in output['results'] for error in batch['errors']]
    feature_s = perf_counter() - features_started
    rank_started = perf_counter()
    result = select_weighted_fast_cost_v1(pool, features, policy, native_choice,
        source=(view['guarded_snapshot']['source'] if not view['errors'] else expected_source),
        pool_id=pool_id, contract_errors=errors,
        previous_executed_candidate_id=previous_executed_candidate_id)
    ranking_s = perf_counter() - rank_started
    result['feature_rows'] = features
    result['native_options'] = [dict(option) for option in pool]
    result['timing'] = dict(guard_view_s=view_s, fast_features_s=feature_s, ranking_s=ranking_s,
                           cost_total_s=perf_counter()-started)
    return result


def finalize_selection_v1(pools, source, policy, candidate_id, speed, mode, *, pending_steps=0,
                          result_ready_s=None, native_rollout_s=None):
    """Record the real state-machine outcome, without feeding diagnostics back."""
    recent = next((p for p in reversed(pools) if p['pool_returned_option'] is not None), None)
    for pool in pools:
        returned = pool['pool_returned_option']
        override = returned is not None and (returned['candidate_id'] != candidate_id
                    or returned['target_speed_mps'] != speed)
        pool['outer_guard_override'] = override
        pool['executed_candidate_id'] = candidate_id
        pool['hysteresis_executed'] = False  # Env acknowledges physical execution later
        pool['outer_guard_reason'] = ('pending_side_confirmation' if 0 < pending_steps < 3
                                      else 'state_machine:' + mode) if override else None
    reasons = [p['cost_fallback_reason'] for p in pools if p['cost_fallback']]
    try:
        policy.validate()
        metadata=policy.metadata()
    except (AttributeError, ValueError, TypeError):
        metadata=None
    return dict(schema='weighted_fast_cost_source_v1', version=1, source=dict(source) if isinstance(source,dict) else None, policy=metadata,
        selection_scope='simulator_side_pool', experimental_policy=True, real_vehicle_authorized=False,
        influences_simulated_selection=True, cost_selection_invoked=bool(pools), pools=pools,
        native_pool_choice=recent['native_pool_choice'] if recent else None,
        cost_pool_recommendation=recent['cost_pool_recommendation'] if recent else None,
        pool_returned_option=recent['pool_returned_option'] if recent else None,
        executed_candidate_id=candidate_id, executed_target_speed=speed, executed_mode=mode,
        outer_guard_override=any(p['outer_guard_override'] for p in pools),
        outer_guard_reason=next((p['outer_guard_reason'] for p in reversed(pools) if p['outer_guard_override']), None),
        cost_fallback=bool(reasons), cost_fallback_reason=';'.join(reasons) if reasons else None,
        not_invoked_reason=None if pools else 'no_side_pool', total_cost=None,
        **{k:recent.get(k) if recent else None for k in HYSTERESIS_FIELDS},
        timing=dict(result_ready_s=result_ready_s, native_rollout_s=native_rollout_s))
