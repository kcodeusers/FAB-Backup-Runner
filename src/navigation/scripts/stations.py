"""Offline inspection of existing navigation profiles; no ROS goal client."""
import argparse
import json
import math
from pathlib import Path

NAV = Path(__file__).resolve().parents[1]


def load_profile(path, backend_bindings=None):
    cfg = json.loads((NAV/'tests/nav_profile/config/smoke.json').read_text())
    cfg.update(json.loads(Path(path).read_text()))
    if backend_bindings:
        cfg['backend'] = json.loads(Path(backend_bindings).read_text())['backend']
    definitions = {}
    if not cfg.get('stations'): raise ValueError('No stations')
    for station in cfg['stations']:
        if not isinstance(station.get('station_id'), str) or not station['station_id']:
            raise ValueError('Missing station_id')
        if station.get('frame_id')!='map': raise ValueError('Only reviewed map-frame stations are supported')
        for key in ('approach','dock'):
            pose = station.get(key, [])
            if len(pose)!=3 or any(isinstance(v, bool) or not isinstance(v, (int,float)) or not math.isfinite(v) for v in pose):
                raise ValueError(f'Invalid {key}: {station["station_id"]}')
        if station.get('dock_direction',1) not in (-1,1): raise ValueError('Invalid dock direction')
        name = station['station_id']
        if name in definitions and definitions[name]!=station:
            raise ValueError('Conflicting duplicate station: '+name)
        definitions[name] = station
    cfg['station_definitions'] = definitions
    return cfg


def describe(cfg):
    backend = cfg.get('backend')
    missing = [] if not backend else [name for name in backend['required_destinations']
        if backend['station_bindings'].get(name) not in cfg['station_definitions']]
    return dict(stations=list(cfg['station_definitions'].values()), robot_id=cfg['robot_id'],
        nav2_action=f"/{cfg['robot_id']}/navigate_to_pose", final_velocity=f"/{cfg['robot_id']}/cmd_vel",
        frame='map', position_source=cfg['position_source'],scene=cfg.get('scene'),work_references=cfg.get('work_references',{}),
        command_limits=cfg.get('isaac_command_profile'),drive_model=cfg.get('drive_model'),asset_runtime=cfg.get('asset_runtime'), planner='existing NavFn A* + DWB',
        backend=backend, unconfirmed_backend_ports=missing,
        runtime_ready=False, scope='offline config only; no USD/TF/physics validation')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--profile', type=Path, default=NAV/'tests/config/empty_robot_ports.json')
    p.add_argument('--backend-bindings', type=Path)
    p.add_argument('--list', action='store_true')
    p.add_argument('--dry-run', action='store_true')
    args = p.parse_args()
    try: result = describe(load_profile(args.profile, args.backend_bindings))
    except (ValueError, KeyError, TypeError) as error: p.error(str(error))
    print(json.dumps(result, indent=2, ensure_ascii=False))
    return 2 if result['unconfirmed_backend_ports'] else 0


if __name__=='__main__': raise SystemExit(main())
