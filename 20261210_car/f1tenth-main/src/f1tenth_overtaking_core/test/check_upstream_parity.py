"""Compare both full planners on identical recorded poses, car state and fixed lead speed.

Run from the 9b24294 simulator checkout with the ROS core on PYTHONPATH.
"""
import argparse
from collections import Counter
from dataclasses import replace
import gzip
import json
import math
from pathlib import Path
from time import perf_counter
from types import SimpleNamespace

import numpy as np
import yaml

from f1tenth_benchmarks.research.overtaking import two_car_env as sim
from f1tenth_benchmarks.research.overtaking.fast_cost_selector_v1 import WeightedFastCostPolicyV1 as SimPolicy
from f1tenth_benchmarks.research.overtaking.millimetre_domain import MillimetreDomain as SimDomain
from f1tenth_benchmarks.research.overtaking.track_data import TrackData
from f1tenth_overtaking_core.geometry import load_geometry
from f1tenth_overtaking_core.collision.discs import OccupancyMap, ThreeDiscBody
from f1tenth_overtaking_core.overtaking.fast_cost_selector_v1 import WeightedFastCostPolicyV1
from f1tenth_overtaking_core.overtaking.fast_cost_v1 import FastDomainContext
from f1tenth_overtaking_core.overtaking.footprint_lookup import FootprintLookup
from f1tenth_overtaking_core.overtaking.millimetre_domain import MillimetreDomain
from f1tenth_overtaking_core.overtaking.mm_bspline_repair import BudgetedDomainGenerator
from f1tenth_overtaking_core.overtaking.native_option_summary_v1 import NativeOptionSummaryV1
from f1tenth_overtaking_core.overtaking.reference_lookup import get_reference_lookup
from f1tenth_overtaking_core.overtaking.rollout import SingleTrackRollout
from f1tenth_overtaking_core.overtaking.session import SessionConfig, make_plan
from f1tenth_overtaking_core.overtaking.two_car_decision import OvertakingSelector
from f1tenth_overtaking_core.runtime import frozen_startup_gc
from f1tenth_overtaking_core.sampling import sample_candidate_xy
from f1tenth_overtaking_core.tracking import OpenCandidatePP


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bundle', type=Path)
    parser.add_argument('frames', type=Path)
    parser.add_argument('model', type=Path)
    parser.add_argument('--side-continuation', action='store_true',
                        help='exercise an already active pass with a distant constant-speed opponent')
    args = parser.parse_args()
    b = args.bundle
    manifest = json.loads((b / 'bundle.json').read_text())
    track = TrackData(b/'geometry', b/manifest['map_yaml'])
    domain = SimDomain.load(b/'domain', track.geometry)
    policy_args = ((.1, .05, .85), (3., .2, 1.), .2)
    env = sim.TwoCarOvertakingEnv(track, domain, phase=2, lead_speed=.6, cost_policy=SimPolicy(*policy_args))
    env.reset()
    model = yaml.safe_load(args.model.read_text())
    wheelbase = model['lf'] + model['lr']
    max_steer = min(model['s_max'], -model['s_min'])
    cfg = SessionConfig(**json.loads((b/'planning.json').read_text()))
    cfg = replace(cfg, max_curvature_inv_m=min(cfg.max_curvature_inv_m, math.tan(max_steer)/wheelbase))
    env.selector.cruise_speed = cfg.speed_mps
    env.config = env.ego.config = cfg
    geo = load_geometry(b/'geometry', b/manifest['map_yaml'], inspect=True)
    rd = MillimetreDomain.load(b/'domain', geo)
    lookup = get_reference_lookup(geo, domain=rd)
    assert lookup.source == 'domain_offline_u_sites'
    foot = FootprintLookup(geo, cfg, b/manifest['footprint_lookup'])
    generator = BudgetedDomainGenerator(rd, budget_s=.04, repair_candidates=(1, 2, 4, 5), lateral_inset_m=.12)
    env.ego.vehicle = SimpleNamespace(wheelbase=wheelbase, max_steer=max_steer)
    body = ThreeDiscBody(cfg.footprint_length_m, cfg.footprint_width_m)
    occ = OccupancyMap.from_raster(geo.raster)
    # Compile the three-disc Numba batch kernel before timed frames, matching path_generation.
    warm_ref = lookup.reference(0.)
    foot.occupancy.first_intersecting_pose(
        np.asarray(body.centres([*warm_ref['xy'], warm_ref['psi']]), dtype=np.float64)[None, :, :],
        body.radius + cfg.footprint_clearance_m)
    controller = SimpleNamespace(config=cfg, lookahead=lambda speed: cfg.pp_lookahead_m,
        pursuit=lambda p: OpenCandidatePP(p['xy'], cfg.speed_mps, cfg.pp_lookahead_m, wheelbase, max_steer))
    observer = NativeOptionSummaryV1('ros-compare')
    context = dict(map_id=manifest['map_id'], geometry_id=geo.geometry_id,
                   geometry_revision=env.selector.cost_source_context['geometry_revision'], frame_id='map')
    observer.bind_context(**context)
    selector = OvertakingSelector(geo, controller, cfg.speed_mps, rollout=None, body=body,
        timestep=model['timestep'], pair_clearance=.05, wall_clearance=.05, option_summary=observer,
        cost_policy=WeightedFastCostPolicyV1(*policy_args),
        cost_domain=FastDomainContext.from_domain(rd, geometry_id=geo.geometry_id,
                                                 geometry_revision=context['geometry_revision']),
        cost_source_context=dict(context, run_id=observer.run_id))
    with gzip.open(args.frames, 'rt') as stream:
        frames = [f for f in json.load(stream) if f.get('plan')]
    times = [[], []]
    modes, pools = Counter(), Counter()
    integration_substeps = 10 if manifest['map_id'] == 'new' else 1
    assert env.sim.cars[0].integration_substeps == integration_substeps
    gc_context = None
    try:
        for i, frame in enumerate([frames[0]] + frames):
            ego = frame['ego_state']
            lead = dict(frame['lead_state'], speed_mps=.6)
            # PointStamped supplies XY only. Use the map tangent and preserve measured d.
            lead_xy = lead['pose'][:2]
            yaw = geo.to_frenet(lead_xy)['psi_reference']
            lead.update(pose=[*lead_xy, yaw], frenet=geo.to_frenet(lead_xy, yaw=yaw))
            if args.side_continuation:
                # Exercise continuation on both sides using a physically consistent pose ahead.
                gap = geo.curve.L / 2.
                s_lead = (ego['frenet']['s_wrapped'] + gap) % geo.curve.L
                ref = geo.reference(s_lead)
                lead.update(pose=[*ref['xy'], ref['psi']], delta_s_unwrapped_m=gap,
                            frenet=dict(lead['frenet'], s_wrapped=s_lead, d=0., e_psi=0., jacobian=1.))
                selector.side = env.selector.side = 1 if i % 2 else -1
                selector.mode = env.selector.mode = 'pass'
            state = np.asarray(ego['physical_state'])
            steering = float(state[2])
            buffer = np.array([steering, steering])
            car = env.sim.cars[0]
            car.params.update(model)
            car.state, car.steer_buffer = state.copy(), buffer.copy()
            env.steer_ticks = env.selector.steer_ticks = 5
            env.control_step = ego['control_step']
            env.sim.physics_tick = i % 5
            env.selector.held_steering = selector.held_steering = steering
            before = perf_counter()
            env.option_summary.begin_source(ego, lead)
            a = env._make_plan(ego, lead)
            env.option_summary.attach_plan(a)
            expected = env.selector(a, ego, lead)
            env.option_summary.finish_source()
            sim_time = perf_counter() - before
            before = perf_counter()
            policy = selector.plan_policy(lead, ego)
            if generator.target_policy != policy:
                generator.previous.clear()
                generator.target_policy = policy
            # ROS VehicleState carries projected values plus static_projection_matches.
            ego_frenet = {k: ego['frenet'][k] for k in
                          ('valid', 's_wrapped', 'd', 'e_psi', 'jacobian')}
            if ego['frenet'].get('static_projection_matches') is True:
                ego_frenet.update(
                    geometry_id=geo.geometry_id,
                    selection_mode='continuity',
                    static_projection_matches=True,
                    xy=list(ego['pose'][:2]),
                    yaw=ego['pose'][2],
                )
            ros_ego = dict(ego, frenet=ego_frenet)
            plan = make_plan(geo, ros_ego, cfg, str(ego['control_step']), generator=generator, footprint_lookup=foot)
            ref_cache = {}
            for p in plan['paths']:
                if p['sampled_valid'] and p.get('footprint_sampled_valid'):
                    p['xy'] = sample_candidate_xy(geo, p, cfg.lookahead_m, reference_cache=ref_cache)
            # Only the fields sent through CandidatePaths reach the decision node.
            plan['paths'] = [dict(candidate_id=p['candidate_id'], target_d_m=p.get('target_d_m') or 0.,
                                  sampled_valid=p['sampled_valid'],
                                  footprint_sampled_valid=p.get('footprint_sampled_valid', False),
                                  reason=p.get('reason') or '', xy=p.get('xy', np.empty((0, 2))),
                                  path_type=('reference_centerline' if p['candidate_id'] == 3
                                             and policy != 'centerline_return' else 'state_matched_trajectory'))
                             for p in plan['paths']]
            selector.rollout = SingleTrackRollout(controller, body, occ, params=model, timestep=.01,
                steer_ticks=5, physics_tick=i % 5, state=state, steer_buffer=buffer, pair_clearance=.05,
                wall_clearance=.05, integration_substeps=integration_substeps)
            selector.rollout.option_summary = selector.option_summary
            selector.option_summary.begin_source(ego, lead)
            selector.option_summary.attach_plan(plan)
            actual = selector(plan, ego, lead)
            selector.option_summary.finish_source()
            ros_time = perf_counter() - before
            if not i:
                selector.reset()
                env.selector.reset()
                generator.previous.clear()
                env.generator.previous.clear()
                gc_context = frozen_startup_gc()
                gc_context.__enter__()
                continue
            for key in ('selection_reason', 'selected_candidate_id', 'target_speed_mps'):
                assert expected[key] == actual[key], (i, key, expected[key], actual[key])
            if actual['selected_path']:
                points = sim.sample_candidate_xy(env.geometry, expected['selected_path'], cfg.lookahead_m)
                np.testing.assert_allclose(actual['selected_path']['xy'], points, rtol=0, atol=1e-7)
            assert len(expected['cost_selection']['pools']) == len(actual['cost_selection']['pools'])
            for ref, candidate in zip(expected['cost_selection']['pools'], actual['cost_selection']['pools']):
                assert ref['status'] == candidate['status']
                if ref['status'] == 'weighted_selection':
                    pools['multiple_safe_options'] += int(len(ref['ranking']) > 1)
                    for field in ('candidate_id', 'target_speed_mps'):
                        assert [row[field] for row in ref['ranking']] == [row[field] for row in candidate['ranking']]
                    np.testing.assert_allclose([x['total_cost'] for x in ref['ranking']],
                                               [x['total_cost'] for x in candidate['ranking']], atol=1e-8)
                pools[candidate['status']] += 1
            modes[actual['selection_reason']] += 1
            times[0].append(sim_time)
            times[1].append(ros_time)
    finally:
        if gc_context is not None:
            gc_context.__exit__(None, None, None)
    if args.side_continuation:
        assert pools['weighted_selection'] and pools['multiple_safe_options'], pools
    for label, values in zip(('sim', 'ROS core'), times):
        ms = np.array(values)*1000
        print(label, 'under 100 ms', int(sum(ms <= 100)), '/', len(ms), 'median/p95 ms', np.percentile(ms,[50,95]))
    print('matching modes', dict(modes), 'cost pools', dict(pools))


if __name__ == '__main__':
    main()
