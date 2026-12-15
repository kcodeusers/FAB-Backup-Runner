"""Evidence audit; simulation GT only, never arm or localization validation."""
import argparse,json,math
from pathlib import Path
from collections import Counter

def rows(path, errors):
 result=[]
 if not path.exists(): return result
 for number,line in enumerate(path.read_text().splitlines(),1):
  try:
   value=json.loads(line)
   if not isinstance(value,dict): raise ValueError('row is not an object')
   result.append(value)
  except ValueError as error: errors.append(dict(file=path.name,line=number,error=str(error)))
 return result
def maximum(values): return max(values, default=None)
def angle(a):return math.atan2(math.sin(a),math.cos(a))
def command_envelope(commands, profile, holonomic=False):
 """Audit every commanded axis; a zero request is not a measured stop."""
 count=3 if holonomic else 2
 metrics=dict(max_normal_command_acceleration=[None]*count,max_normal_command_jerk=[None]*count)
 if not commands or not profile:return metrics,False
 if any(len(r.get('shaped',[]))!=count or not all(math.isfinite(v) for v in r['shaped']) for r in commands):return metrics,False
 pairs=[(a,b) for a,b in zip(commands,commands[1:]) if a['valid'] and b['valid'] and b['t']>a['t']]
 triples=[(a,b,c) for a,b,c in zip(commands,commands[1:],commands[2:]) if a['valid'] and b['valid'] and c['valid'] and a['t']<b['t']<c['t']]
 metrics['max_normal_command_acceleration']=[maximum(abs(b['shaped'][j]-a['shaped'][j])/(b['t']-a['t']) for a,b in pairs) for j in range(count)]
 metrics['max_normal_command_jerk']=[maximum(abs((c['shaped'][j]-b['shaped'][j])/(c['t']-b['t'])-(b['shaped'][j]-a['shaped'][j])/(b['t']-a['t']))/((c['t']-a['t'])/2) for a,b,c in triples) for j in range(count)]
 shape=profile['command_smoothing'];cap=profile['cmd_vel_limits']
 limits=[cap['linear_m_s']];accelerations=[shape['linear_accel_decel_m_s2']];jerks=[shape['linear_jerk_m_s3']]
 if holonomic:
  limits.append(cap['lateral_m_s']);accelerations.append(shape['lateral_accel_decel_m_s2']);jerks.append(shape['lateral_jerk_m_s3'])
 limits.append(cap['angular_rad_s']);accelerations.append(shape['angular_accel_decel_rad_s2']);jerks.append(shape['angular_jerk_rad_s3'])
 valid=[r for r in commands if r['valid']]
 ok=bool(pairs and triples) and all(max(abs(r['shaped'][j]) for r in valid)<=limits[j]+1e-4 and metrics['max_normal_command_acceleration'][j]<=accelerations[j]+1e-4 and metrics['max_normal_command_jerk'][j]<=jerks[j]+1e-4 for j in range(count))
 if holonomic:
  for row in valid:
   vx, vy, yaw = row['shaped']
   speed_cap = cap.get('forward_only_m_s', cap['translation_m_s']) if vx > 0. and vy == 0. and yaw == 0. else cap['translation_m_s']
   ok = ok and math.hypot(vx, vy) <= speed_cap + 1e-4
 return metrics,ok

def verify(root):
 read_errors=[]
 r=root/'run';cfg=json.loads((root/'profile/config/smoke.json').read_text());result=json.loads((r/'result.json').read_text()) if (r/'result.json').exists() else dict(status='NO_RESULT',failure='missing_executor_result',events=[])
 holonomic=cfg.get('drive_model')=='mecanum_4wd'
 state=[s for s in rows(r/'state.jsonl',read_errors) if 'state' in s]
 physics=[s for s in rows(r/'asset_physics.jsonl',read_errors) if 'yaw' in s]
 summary={'status':result['status'],'failure':result['failure'],'conditions':{'empty_robot':True,'arm':'mock_unchanged','fleet':'mock_unchanged','position_source':'simulator_ground_truth','dock_workspace':cfg['dock'],'dock_entry':cfg.get('dock_entry',cfg['dock'])},'stations':[],'checks':{}}
 for i,st in enumerate(cfg['stations']):
  ev=[s for s in result['events'] if s.get('leg')==i]
  by={s['event']:s['stamp'] for s in ev}
  hold=[s for s in state if s['command_id']==f'smoke_{i}' and s['state'] in ['ARM_HOLD','WAIT_DEPARTURE']]
  at=[s for s in state if s['command_id']==f'smoke_{i}' and s['stamp']>=by.get('amr_arrived_docked',math.inf)]
  d={'leg':i,'station_id':st['station_id'],'events':by,'approach':st['approach'],'dock':st['dock'],'hold_samples':len(hold)}
  if 'approach_arrived' in by:d['travel_s']=by['approach_arrived']-by['move_accepted']
  if 'amr_arrived_docked' in by:d['docking_s']=by['amr_arrived_docked']-by['approach_arrived']
  if hold:
   d['hold_max_position_error_m']=max(s['dock_error_m'] for s in hold)
   d['hold_max_yaw_error_rad']=max(abs(angle(st['dock'][2]-s['pose'][2])) for s in hold)
   d['hold_max_sdk_linear_mps']=max(abs(s['actual_speed'][0]) for s in hold)
   d['hold_max_sdk_angular_rps']=max(abs(s['actual_speed'][1]) for s in hold)
   ps=[s for s in physics if hold[0]['stamp']<=s['t']<=hold[-1]['stamp']]
   if len(ps)>1:
    d['hold_pose_delta_max_linear_mps']=maximum(math.dist(a['position'][:2],b['position'][:2])/(b['t']-a['t']) for a,b in zip(ps,ps[1:]) if b['t']>a['t'])
    d['hold_pose_delta_max_angular_rps']=maximum(abs(angle(b['yaw']-a['yaw']))/(b['t']-a['t']) for a,b in zip(ps,ps[1:]) if b['t']>a['t'])
    d['hold_max_drift_m']=max(math.dist(ps[0]['position'][:2],s['position'][:2]) for s in ps)
  summary['stations'].append(d)
 fixtures=[s['drive_status']['work_pose_hold'] for s in state if s.get('drive_status',{}).get('work_pose_hold',{}).get('active')]
 summary['conditions'].update(ideal_simulation_work_fixture_used=bool(fixtures),physical_docking_precision_validated=False if fixtures else None)
 if fixtures:
  summary['work_pose_fixture_evidence']=fixtures
  summary['measurement_scope']='observed poses include explicit ideal fixture alignment;not physical docking/levelling/load stability evidence'
 checks=summary['checks']
 delivered=json.loads((r/'observed.json').read_text()) if (r/'observed.json').exists() else {}
 summary['telemetry_delivery']=delivered
 checks['terminal_state_delivered']=delivered.get('terminal_state')==result['status'] and delivered.get('messages',0)>0 and cfg['position_source'] in delivered.get('position_sources',[])
 if cfg.get('station_catalog'):
  preflight=json.loads((r/'station_preflight.json').read_text()) if (r/'station_preflight.json').exists() else dict(status='NOT_MEASURED',selected=[])
  summary['station_correspondence']=preflight['selected']
  checks['actual_usd_port_correspondence']=preflight['status']=='PASS' and len(preflight['selected'])==len(cfg['stations']) and all(a['station_id']==b['station_id'] and a['prim']==b['reference_prim'] and a['facility_id']==b['facility_id'] and a['facility_type']==b['facility_type'] for a,b in zip(preflight['selected'],cfg['stations']))
 if cfg.get('egress_to_approach'):
  summary['egress']=[]
  for i in range(len(cfg['stations'])-1):
   ev={s['event']:s['stamp'] for s in result['events'] if s.get('leg')==i}
   following=next((s['stamp'] for s in result['events'] if s.get('leg')==i+1 and s['event']=='move_accepted'),None)
   valid=all(k in ev for k in ['mock_fleet_departure_permitted','amr_egress_started','amr_egress_complete']) and following is not None
   if valid:valid=ev['mock_fleet_departure_permitted']<=ev['amr_egress_started']<ev['amr_egress_complete']<=following
   summary['egress'].append(dict(leg=i,station_id=cfg['stations'][i]['station_id'],ordered_departure_egress_next_goal=valid,events=ev,following_move_accepted=following))
  checks['egress_before_next_navigation']=all(s['ordered_departure_egress_next_goal'] for s in summary['egress'])
 checks['all_legs_docked']=all('amr_arrived_docked' in s['events'] for s in summary['stations'])
 checks['continuous_hold_within_workspace']=all(s.get('hold_samples',0)>0 and s['hold_max_position_error_m']<=cfg['dock']['position_m'] and s['hold_max_yaw_error_rad']<=cfg['dock']['yaw_rad'] and s['hold_max_sdk_linear_mps']<=cfg['dock']['linear_mps'] and s['hold_max_sdk_angular_rps']<=cfg['dock']['angular_rps'] and (s.get('hold_pose_delta_max_linear_mps') if s.get('hold_pose_delta_max_linear_mps') is not None else math.inf)<=cfg['dock']['linear_mps'] and (s.get('hold_pose_delta_max_angular_rps') if s.get('hold_pose_delta_max_angular_rps') is not None else math.inf)<=cfg['dock']['angular_rps'] for s in summary['stations'])
 checks['zero_command_during_hold']=bool(state) and any(s['state'] in ['ARM_HOLD','WAIT_DEPARTURE'] for s in state) and all(s['final_command']==([0.,0.,0.] if holonomic else [0.,0.]) for s in state if s['state'] in ['ARM_HOLD','WAIT_DEPARTURE'])
 bounds=cfg['reservation']['center_bounds_m']
 checks['within_test_region']=bool(state) and any(s['pose'] for s in state) and all(bounds[0]<=s['pose'][0]<=bounds[1] and bounds[2]<=s['pose'][1]<=bounds[3] for s in state if s['pose'])
 plans=[s for s in rows(r/'nav_trace.jsonl',read_errors) if s.get('kind')=='path']
 checks['planned_path_within_region']=bool(plans) and all(bounds[0]<=x<=bounds[1] and bounds[2]<=y<=bounds[3] for p in plans for x,y in p['poses'])
 summary['isaac_errors']=[s for s in ((r/'isaac.log').read_text().splitlines() if (r/'isaac.log').exists() else []) if '[Error]' in s]
 checks['no_isaac_errors']=not summary['isaac_errors']
 summary['max_sample_displacement_m']=maximum(math.dist(a['position'][:2],b['position'][:2]) for a,b in zip(physics,physics[1:]))
 summary['physical_track_distance_m']=None if len(physics)<2 else sum(math.dist(a['position'][:2],b['position'][:2]) for a,b in zip(physics,physics[1:]))
 commands=rows(r/'commands.jsonl',read_errors)
 if commands:
  metrics,within_limits=command_envelope(commands,cfg.get('isaac_command_profile',{}),holonomic)
  summary.update(metrics)
  checks['normal_command_limits']=within_limits

 contacts=rows(r/'contacts.jsonl',read_errors)
 if contacts:
  other=[s for s in contacts if all('/World/Floor/' not in s[k] for k in ['collider0','collider1']) and any(sum(v*v for v in impulse)>1e-12 for impulse in s['impulse'])]
  summary['non_floor_contact_pairs']=dict(Counter((s['collider0']+' | '+s['collider1']) for s in other));checks['no_non_floor_contact']=not other
 summary['log_parse_errors']=read_errors
 checks['logs_parseable']=not read_errors
 checks['physical_observations_available']=len(physics)>1
 checks['isaac_log_available']=(r/'isaac.log').exists()
 checks['command_samples_available']=len(commands)>2
 summary['unmeasured']=[k for k in ['max_sample_displacement_m','physical_track_distance_m','max_normal_command_acceleration','max_normal_command_jerk'] if summary.get(k) is None or (isinstance(summary.get(k),list) and None in summary[k])]
 summary['passed']=result['status']=='COMPLETE' and all(checks.values())
 (root/'verification.json').write_text(json.dumps(summary,indent=2)+'\n')
 return summary
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('root',type=Path);a=p.parse_args();d=verify(a.root);print(json.dumps(d,indent=2));raise SystemExit(0 if d['passed'] else 1)
