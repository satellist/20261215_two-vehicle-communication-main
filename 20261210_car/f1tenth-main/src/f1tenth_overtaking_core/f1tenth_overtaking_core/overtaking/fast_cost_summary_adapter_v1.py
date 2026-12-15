# SPDX-License-Identifier: Apache-2.0
# Adapted from f1tenth_benchmarks 9b24294.
"""Small same-call metadata join; no source authentication or control effects."""
from .fast_cost_v1 import evaluate_fast_cost_features,number,FLAGS

EXPECTED_FIELDS=('run_id','map_id','geometry_id','geometry_revision','frame_id',
                 'source_control_step','source_sim_time_s','source_pose')


def adapt_native_option_summary(summary,plan,native_options,*,expected_source):
    errors=[]
    def reject(reasons):
        return dict(errors=reasons,batches=[],option_validation=[],
            verification='guarded_snapshot_metadata_checks_not_authentication')
    if not isinstance(summary,dict)or summary.get('schema')!='native_option_summary_v1'or summary.get('version')!=1:
        return reject(['missing_or_unsupported_summary'])
    if summary.get('summary_valid') is not True or summary.get('observer_status')!='available' or summary.get('observer_failure_reason') is not None:
        return reject(['guarded_summary_invalid_or_unavailable'])
    if (summary.get('inspection_only') is not True or summary.get('planning_allowed') is not False
            or summary.get('formal_comparison_qualified') is not False or summary.get('total_cost') is not None):
        return reject(['invalid_inspection_flags'])
    if (not isinstance(expected_source,dict)or not isinstance(summary.get('source'),dict)
            or not isinstance(native_options,list)or any(not isinstance(o,dict)for o in native_options)
            or any(not isinstance(summary.get(k),list)or any(not isinstance(x,dict)for x in summary[k])for k in ('groups','paths','options'))
            or not isinstance(summary.get('errors'),list)or any(not isinstance(x,str)for x in summary['errors'])):
        return reject(['malformed_summary_envelope'])
    src=summary['source']
    if (type(src.get('source_epoch'))is not int or src['source_epoch']<0
            or type(src.get('source_control_step'))is not int or not number(src.get('source_sim_time_s'))
            or not isinstance(src.get('source_pose'),(list,tuple))or len(src['source_pose'])!=3 or not all(number(x)for x in src['source_pose'])
            or any(not isinstance(src.get(k),str)or not src[k]for k in ('run_id','map_id','geometry_id','geometry_revision','frame_id'))
            or src.get('plan_id')is not None and type(src['plan_id'])not in (int,str)):
        return reject(['invalid_source_fields'])
    if plan is not None and (not isinstance(plan,dict)or not isinstance(plan.get('paths'),list)
            or any(not isinstance(p,dict)for p in plan['paths'])):
        return reject(['malformed_plan'])
    if (any(expected_source.get(k)is None for k in EXPECTED_FIELDS)
            or not isinstance(expected_source.get('source_pose'),(list,tuple))
            or len(expected_source['source_pose'])!=3 or not all(number(x)for x in expected_source['source_pose'])):
        return reject(['missing_or_invalid_expected_source'])
    if any(src.get(k)!=expected_source[k]for k in EXPECTED_FIELDS if k!='source_pose')or tuple(src['source_pose'])!=tuple(expected_source['source_pose']):errors.append('expected_source_mismatch')
    if any('candidate_id'not in o or type(o.get('option_index'))is not int
            or o.get('candidate_id')is not None and type(o['candidate_id'])is not int
            or o.get('source_plan_id')is not None and type(o['source_plan_id'])not in (int,str)
            or any(o.get(k)is not None and not isinstance(o[k],str)for k in ('prediction_group_id','path_id'))for o in summary['options']):
        return reject(['malformed_option_identity_fields'])
    errors+=summary.get('errors',[])
    for label,items,key in [('group',summary.get('groups',[]),'prediction_group_id'),('evaluation',summary.get('options',[]),'evaluation_id'),('path',summary.get('paths',[]),'path_id')]:
        ids=[x.get(key)for x in items]
        if any(not isinstance(i,str)for i in ids)or len(set(ids))!=len(ids):errors.append('duplicate_or_invalid_'+label+'_identity')
    if len(native_options)!=len(summary.get('options',[])):errors.append('native_option_count_mismatch')
    if errors:return reject(errors)
    groups={g['prediction_group_id']:g for g in summary.get('groups',[])}
    paths={p['path_id']:p for p in summary.get('paths',[])}
    seen=set();batches={};diagnostics=[];path_identities={};conflicts={}
    for index,record in enumerate(summary.get('options',[])):
        reasons=list(errors);native=native_options[index]if index<len(native_options)else{}
        if (record.get('option_index')!=index or record.get('candidate_id')!=native.get('candidate_id')
                or record.get('target_speed_mps')!=native.get('target_speed_mps')
                or record.get('native_safe')!=native.get('safe')or record.get('native_reason')!=native.get('reason')
                or(record.get('candidate_id')is None and record.get('reference')!=native.get('reference'))):
            reasons.append('native_option_identity_or_status_mismatch')
        for s,n in [('min_pair_clearance_m','min_pair_clearance_m'),('relative_s_progress_m','relative_s_progress_m')]:
            a,b=record.get(s),native.get(n)
            if (a is None)!=(not number(b))or(a is not None and a!=b):reasons.append('native_value_mismatch:'+s)
        eid=record.get('evaluation_id')
        if not isinstance(eid,str)or eid in seen:reasons.append('duplicate_or_missing_evaluation_id')
        seen.add(eid)
        prefix=f'{src.get("run_id")}:s{src.get("source_epoch")}:'
        if not isinstance(eid,str)or not eid.startswith(prefix+'e'):reasons.append('evaluation_source_namespace_mismatch')
        group=groups.get(record.get('prediction_group_id'));valid_group=group is not None
        if group is None:reasons.append('missing_actual_prediction_group')
        else:
            grid=group.get('requested_sample_times_s',[])
            if (group.get('identity_evidence')!='assigned_at_actual_predict_lead_call'
                    or not group['prediction_group_id'].startswith(prefix+'g')
                    or record.get('requested_time_grid_id')!=group.get('requested_time_grid_id')
                    or group.get('requested_time_grid_id')!=group['prediction_group_id']+':grid'
                    or not isinstance(grid,(list,tuple))or not grid or group.get('requested_horizon_s')!=grid[-1]
                    or group.get('requested_start_s')!=0. or group.get('lead_prediction_count')!=len(grid)
                    or grid[0]!=0. or any(not number(t)for t in grid)
                    or any(b<=a for a,b in zip(grid,grid[1:]))):
                reasons.append('invalid_actual_grid_identity');valid_group=False
        requested=group['requested_horizon_s']if valid_group else None
        complete=bool(valid_group and record.get('rollout_attempted')is True
            and record.get('evaluation_complete')is True and record.get('checked_start_s')==0.
            and record.get('checked_end_s')==requested and record.get('checked_sample_count')==len(group['requested_sample_times_s'])
            and record.get('termination_reason')=='horizon_reached')
        if record.get('evaluation_complete')is True and not complete:reasons.append('contradictory_complete_evidence')
        race=record.get('reference')=='raceline';group_plan=None if race else plan
        if group is not None and (group.get('source_plan_id')!=record.get('source_plan_id')or group.get('kind')!=('raceline'if race else 'candidates')):
            reasons.append('prediction_group_plan_or_kind_mismatch')
        if not race and (plan is None or record.get('source_plan_id')!=plan.get('plan_id')or src.get('plan_id')!=plan.get('plan_id')):
            reasons.append('plan_at_evaluation_mismatch')
        if not race and plan is not None:
            candidate=next((p for p in plan.get('paths',[])if p.get('candidate_id')==record.get('candidate_id')),None)
            if candidate is None or candidate.get('path_type')!=record.get('path_type')or record.get('reference_only')!=(candidate.get('path_type')=='reference_centerline'):
                reasons.append('candidate_path_semantics_mismatch')
        source=dict(src,plan_id=record.get('source_plan_id'))
        key=(group['prediction_group_id']if valid_group else None,source['plan_id'])
        if key not in batches:
            batches[key]=dict(source=source,native_source=dict(source),plan=group_plan,options=[],tracking_geometry={})
            path_identities[key]={};conflicts[key]=set()
        if record.get('candidate_id')in conflicts[key]:reasons.append('conflicting_candidate_pp_identity')
        option=dict(native,option_index=record.get('option_index'),evaluation_id=eid,prediction_group_id=group['prediction_group_id']if valid_group else None,
            requested_time_grid_id=group['requested_time_grid_id']if valid_group else None,
            requested_horizon_s=requested,checked_horizon_s=record.get('checked_end_s'),checked_start_s=record.get('checked_start_s'),
            evaluation_complete=complete,termination_reason=record.get('termination_reason'),native_summary_contract_valid=not reasons)
        batches[key]['options'].append(option)
        path=paths.get(record.get('path_id'))
        if path is not None and not reasons:
            if (path.get('candidate_id')!=record.get('candidate_id')or path.get('source_plan_id')!=record.get('source_plan_id')
                    or path.get('reference_only')is not record.get('reference_only')or not path['path_id'].startswith(prefix+'p')):
                option['native_summary_contract_valid']=False;reasons.append('pp_path_identity_mismatch')
            else:
                cid=record.get('candidate_id');previous=path_identities[key].get(cid)
                if previous is not None and previous!=path['path_id']:
                    conflicts[key].add(cid)
                    batches[key]['tracking_geometry'].pop(cid,None)
                    option['native_summary_contract_valid']=False
                    for old in batches[key]['options']:
                        if old.get('candidate_id')==cid:
                            old['native_summary_contract_valid']=False
                            for diagnostic in diagnostics:
                                if (diagnostic['evaluation_id']==old['evaluation_id']
                                        and 'conflicting_candidate_pp_identity'not in diagnostic['reasons']):
                                    diagnostic['reasons'].append('conflicting_candidate_pp_identity')
                    reasons.append('conflicting_candidate_pp_identity')
                else:
                    path_identities[key][cid]=path['path_id']
                    if path.get('polyline_length_m')is not None:
                        batches[key]['tracking_geometry'][cid]=dict(polyline_length_m=path['polyline_length_m'],path_id=path['path_id'])
        diagnostics.append(dict(evaluation_id=eid,reasons=reasons))
    return dict(errors=errors,batches=list(batches.values()),option_validation=diagnostics,
                verification='same_call_metadata_consistency_not_content_or_historical_authentication')


def evaluate_native_summary_fast_costs(summary,plan,native_options,*,expected_source,domain=None,clearance_ref_m):
    adapter=adapt_native_option_summary(summary,plan,native_options,expected_source=expected_source)
    results=[evaluate_fast_cost_features(b,domain=domain,clearance_ref_m=clearance_ref_m)for b in adapter['batches']]
    sets=[]
    for batch,result in zip(adapter['batches'],results):
        eligible=[r for r in result['options']if r['comparison_status']=='eligible_for_exploratory_features']
        if len(eligible)>1:
            sets.append(dict(source=dict(batch['source']),prediction_group_id=eligible[0]['prediction_group_id'],
                requested_time_grid_id=eligible[0]['requested_time_grid_id'],requested_horizon_s=eligible[0]['requested_horizon_s'],
                evaluation_ids=[r['evaluation_id']for r in eligible],
                scope='same_source_fixed_time_fast_features',length_scope='geometry_descriptor_cartesian_goal_unconfirmed',**FLAGS))
    return dict(adapter=adapter,results=results,comparison_sets=sets,**FLAGS)
