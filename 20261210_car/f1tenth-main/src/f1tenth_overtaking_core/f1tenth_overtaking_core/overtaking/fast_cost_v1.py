# SPDX-License-Identifier: Apache-2.0
# Adapted from f1tenth_benchmarks 9b24294.
"""Research-only Fast features from native diagnostics and existing road data.

New metrics, NOT replacements claiming exact Cost V1 parity. No geometry search,
rollout, hashing, IO, weights, selection or control. Initialize domain once.
"""
from dataclasses import dataclass
import math
import numpy as np
from scipy.interpolate import BSpline

FLAGS = dict(inspection_only=True, planning_allowed=False,
             formal_comparison_qualified=False, total_cost=None)
SOURCE_FIELDS = ('geometry_id', 'geometry_revision', 'frame_id', 'source_control_step',
                 'source_sim_time_s', 'source_pose', 'plan_id')


def number(value):
    return isinstance(value, (int, float, np.number)) and not isinstance(value, (bool, np.bool_)) and math.isfinite(value)


@dataclass(frozen=True)
class FastDomainContext:
    geometry_id: str
    geometry_revision: str
    length_m: float
    sites: np.ndarray
    curvature: np.ndarray

    @classmethod
    def from_domain(cls, domain, *, geometry_id, geometry_revision):
        if domain.metadata['geometry_id'] != geometry_id or not isinstance(geometry_revision, str) or not geometry_revision:
            raise ValueError('domain_geometry_revision_required')
        s=np.asarray(domain.arrays['sites'], float);k=np.asarray(domain.arrays['kappa'], float);length=float(domain.length)
        if (s.ndim!=1 or len(s)<2 or s.shape!=k.shape or not np.isfinite(s).all()
                or not np.isfinite(k).all() or not number(length) or length<=0
                or np.any(np.diff(s)<=0) or s[0]<0 or s[-1]>=length):
            raise ValueError('invalid_domain_curvature')
        # One startup allocation avoids np.interp(period=...) repeatedly sorting
        # the complete offline road array for each candidate.
        x=np.r_[s[-1]-length,s,s[0]+length];y=np.r_[k[-1],k,k[0]]
        x.setflags(write=False);y.setflags(write=False)
        return cls(geometry_id,geometry_revision,length,x,y)


def fast_path_length(path, lookahead_m, *, domain=None, tracking_geometry=None, step_m=.1):
    """Return (m, method). PP/polyline length first; otherwise a NEW grid proxy.

    The grid proxy trapezoids sqrt((1-k*d)^2+d'^2) over existing domain kappa.
    It is not the exact reference curve integral. No Cartesian conversion.
    """
    if path.get('sampled_valid') is not True:
        return None,'native_path_rejected'
    try:
        if tracking_geometry is not None:
            if 'polyline_length_m' in tracking_geometry:
                length=tracking_geometry['polyline_length_m']
                return (float(length),'native_pp_polyline_m') if number(length) and length>=0 else (None,'invalid_native_polyline_length')
            l2s=np.asarray(tracking_geometry['l2s'],float)
            if l2s.ndim!=1 or len(l2s)<1 or not np.isfinite(l2s).all() or np.any(l2s<0):
                return None,'invalid_existing_pp_segments'
            return float(np.sqrt(l2s).sum()),'existing_pp_polyline_m'
        spec=path.get('spline')
        if spec is None:
            points=np.asarray([[p['x'],p['y']]for p in path.get('points',[])],float)
            if points.ndim!=2 or points.shape[1]!=2 or len(points)<2 or not np.isfinite(points).all():
                return None,'missing_polyline'
            return float(np.linalg.norm(np.diff(points,axis=0),axis=1).sum()),'existing_candidate_polyline_m'
        if domain is None:return None,'missing_offline_domain_or_pp_segments'
        if not number(lookahead_m) or lookahead_m<=0 or not number(step_m) or step_m<=0 or step_m<.01 or lookahead_m/step_m>10000:
            return None,'invalid_bounded_sampling_policy'
        knots=np.asarray(spec['knots'],float);coeff=np.asarray(spec['coefficients'],float);degree=spec['degree']
        if (type(degree)is not int or degree<1 or knots.ndim!=1 or coeff.ndim!=1
                or len(coeff)!=len(knots)-degree-1 or not np.isfinite(knots).all()
                or not np.isfinite(coeff).all() or np.any(np.diff(knots)<0)):
            return None,'invalid_spline'
        origin=spec.get('source_s_origin',path.get('reference_s_origin'))
        if not number(origin) or knots[degree]>0 or knots[-degree-1]<lookahead_m:
            return None,'missing_origin_or_invalid_domain'
        s=np.linspace(0.,lookahead_m,max(1,math.ceil(lookahead_m/step_m))+1)
        spline=BSpline(knots,coeff,degree,extrapolate=False)
        d=spline(s);dp=spline(s,nu=1)
        wrapped=(origin+s)%domain.length_m
        index=np.searchsorted(domain.sites,wrapped,side='right')-1
        x0=domain.sites[index];x1=domain.sites[index+1]
        y0=domain.curvature[index];y1=domain.curvature[index+1]
        # NumPy 1.22 np.interp copies read-only full road arrays. Index just
        # the required cells instead: the same linear grid proxy, O(M log N).
        k=y0+(wrapped-x0)*(y1-y0)/(x1-x0)
        metric=np.hypot(1.-k*d,dp)
        if not np.isfinite(metric).all():return None,'nonfinite_length_proxy'
        return float(np.trapz(metric,s)),'offline_curvature_trapezoid_proxy_m'
    except (KeyError,TypeError,ValueError,IndexError):
        return None,'malformed_length_input'


def fast_risk(minimum_clearance_m, clearance_ref_m):
    """Minimum-clearance shortfall [m], NOT accumulated exposure [m^2 s]."""
    if not number(clearance_ref_m) or clearance_ref_m<0:raise ValueError('explicit_risk_reference_required')
    return max(0.,float(clearance_ref_m)-float(minimum_clearance_m)) if number(minimum_clearance_m) else None


def fast_progress(relative_s_progress_m):
    """Negative native endpoint progress proxy [m], NOT Frenet integral [m s]."""
    return -float(relative_s_progress_m) if number(relative_s_progress_m) else None


def source_errors(source, native_source, plan):
    if not isinstance(source,dict) or any(k not in source or (source[k] is None and not(k=='plan_id' and plan is None)) for k in SOURCE_FIELDS):return ['missing_source']
    if (source['frame_id']!='map' or type(source['source_control_step'])is not int
            or not number(source['source_sim_time_s']) or not isinstance(source['source_pose'],(list,tuple))
            or len(source['source_pose'])!=3 or not all(number(v)for v in source['source_pose'])):return ['invalid_source']
    if not isinstance(native_source,dict) or any(source[k]!=native_source.get(k) for k in SOURCE_FIELDS):return ['native_source_mismatch']
    if plan is None:return []
    if not isinstance(plan,dict):return ['malformed_plan']
    pairs=(('plan_id','plan_id'),('geometry_id','geometry_id'),('source_control_step','source_control_step'),
           ('source_sim_time_s','source_sim_time_s'),('source_pose','source_pose'))
    if any(plan.get(p)!=source[s]for p,s in pairs) or plan.get('frame_id',source['frame_id'])!=source['frame_id']:
        return ['plan_source_mismatch']
    if [p.get('candidate_id')for p in plan.get('paths',[])]!=[1,2,3,4,5]:return ['candidate_order_or_id_mismatch']
    return []


def evaluate_fast_cost_features(batch, *, clearance_ref_m, domain=None, length_step_m=.1,
                                now_sim_time_s=None, max_age_s=None):
    """Pure native-batch adapter. Header matching is metadata join, not binding.

    batch: source, native_source (same-call capture), plan, options; optional
    tracking_geometry maps candidate_id to existing PP l2s under this batch.
    Each option may carry actual group/evaluation IDs and checked horizon.
    Missing native IDs/endpoints are retained; never invented from array order.
    """
    fast_risk(None,clearance_ref_m)
    if not isinstance(batch.get('options',[]),list) or any(not isinstance(o,dict)for o in batch.get('options',[])):raise ValueError('invalid_native_options')
    source=batch.get('source');plan=batch.get('plan');errors=source_errors(source,batch.get('native_source'),plan)
    if domain is not None and not errors and (domain.geometry_id!=source['geometry_id'] or domain.geometry_revision!=source['geometry_revision']):errors.append('domain_revision_mismatch')
    age=None
    if now_sim_time_s is not None:
        if not number(now_sim_time_s) or not number(max_age_s) or max_age_s<0:raise ValueError('explicit_freshness_policy_required')
        if not errors:
            age=float(now_sim_time_s-source['source_sim_time_s'])
            if age<0 or age>max_age_s:errors.append('future_or_stale_source')
    paths={p['candidate_id']:p for p in plan['paths']}if plan is not None and not errors else {}
    lengths={};rows=[]
    for index,option in enumerate(batch.get('options',[])):
        cid=option.get('candidate_id');path=paths.get(cid,{}) if type(cid)is int else {}
        ref=path.get('path_type')=='reference_centerline' or (cid is None and option.get('reference')=='raceline')
        reasons=list(errors)
        if option.get('native_summary_contract_valid') is False:reasons.append('native_summary_contract_invalid')
        if not number(option.get('target_speed_mps')) or option['target_speed_mps']<0:reasons.append('invalid_target_speed')
        if type(cid)is not int and not(cid is None and option.get('reference')=='raceline'):reasons.append('invalid_candidate_identity')
        elif cid is not None and cid not in paths:reasons.append('candidate_not_in_plan')
        if path and path.get('path_type') not in ('state_matched_trajectory','reference_centerline'):reasons.append('unknown_path_type')
        length_key=cid if type(cid)is int or cid is None else ('invalid',index)
        length_errors=errors or (['invalid_candidate'] if not path else [])
        if length_key not in lengths:
            lengths[length_key]=fast_path_length(path,plan.get('generator_settings',{}).get('lookahead_m') if plan else None,
                domain=domain,tracking_geometry=batch.get('tracking_geometry',{}).get(cid),step_m=length_step_m) if not length_errors else (None,'invalid_source_or_identity')
        length,method=lengths[length_key]
        risk=fast_risk(option.get('min_pair_clearance_m'),clearance_ref_m) if not reasons else None
        progress=fast_progress(option.get('relative_s_progress_m')) if not reasons else None
        if reasons:length=None
        checked=option.get('checked_horizon_s');requested=option.get('requested_horizon_s')
        complete=(option.get('evaluation_complete') is True and number(checked) and number(requested)
                  and requested>0 and abs(checked-requested)<=1e-9)
        if option.get('safe')is not True:reasons.append('native_unsafe' if option.get('safe')is False else 'native_safety_unknown')
        if path and(path.get('sampled_valid')is not True or path.get('footprint_sampled_valid')is not True):reasons.append('native_path_rejected_or_unknown')
        if ref:reasons.append('reference_only')
        if not complete:reasons.append('partial_or_unknown_checked_horizon')
        if option.get('prediction_group_id') is None:reasons.append('missing_prediction_group_identity')
        missing=[name for name,val in [('length',length),('risk',risk),('progress',progress)]if val is None]
        if missing:reasons.append('unavailable_features')
        rows.append(dict(option_index=option.get('option_index',index),candidate_id=cid if type(cid)is int else None,target_speed_mps=float(option['target_speed_mps'])if number(option.get('target_speed_mps'))else None,
            evaluation_id=option.get('evaluation_id'),prediction_group_id=option.get('prediction_group_id'),
            requested_time_grid_id=option.get('requested_time_grid_id'),
            checked_start_s=option.get('checked_start_s'),termination_reason=option.get('termination_reason'),
            path_type=path.get('path_type'),reference_only=ref,native_safe=option.get('safe'),native_reason=option.get('reason'),
            sampled_valid=path.get('sampled_valid'),footprint_sampled_valid=path.get('footprint_sampled_valid'),
            requested_horizon_s=float(requested)if number(requested)else None,checked_horizon_s=float(checked)if number(checked)else None,evaluation_complete=complete,
            feature_schema_version=1,
            available_features=[name for name,val in [('fast_length',length),('fast_risk',risk),('fast_progress',progress)]if val is not None],
            feature_method=dict(fast_length=method,fast_risk='native_min_signed_clearance_shortfall_m',fast_progress='negative_native_endpoint_relative_progress_m'),
            optional_features={},
            fast_length_m=length,length_method=method,length_scope='reference_geometry_only'if ref else 'candidate_geometry_only',
            fast_min_clearance_shortfall_m=risk,min_pair_clearance_m=float(option['min_pair_clearance_m'])if number(option.get('min_pair_clearance_m'))else None,
            fast_native_progress_cost_m=progress,native_relative_s_progress_m=float(option['relative_s_progress_m'])if number(option.get('relative_s_progress_m'))else None,
            missing_feature_mask=missing,comparison_status='eligible_for_exploratory_features'if not reasons else 'not_comparable',
            comparison_reasons=reasons,**FLAGS))
    return dict(schema='fast_cost_features_v1',version=1,feature_schema_version=1,source=dict(source) if isinstance(source,dict)and not any(e in errors for e in ('missing_source','invalid_source'))else None,
        source_binding_level='same_call_metadata_join_not_content_or_history_verification',
        source_age_sim_s=age,errors=errors,length_evaluations=len(lengths),options=rows,clearance_ref_m=clearance_ref_m,**FLAGS)
