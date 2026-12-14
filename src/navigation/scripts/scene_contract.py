"""Explicit scene/map pairing; marker goals are never arm docking references."""
from pathlib import Path

DEFAULT=dict(wrapper='isaacpjt/fab_scene/fab_practice_fabmover.usda',environment='isaacpjt/fab_scene/fab_practice_sector.usd',map_yaml='isaacpjt/fab_scene/maps/fabmover_map.yaml',robot_prim='/World/FABMOVER_01',floor_prim='/World/Floor/Slab',map_world_transform='identity_GT_development')

def resolve_scene(repo,profile):
    root=Path(repo).resolve();scene=dict(DEFAULT,**profile.get('scene',{}))
    if scene['map_world_transform']!='identity_GT_development':raise ValueError('Non-identity scene/map transform requires a reviewed localisation adapter')
    for key in ('wrapper','environment','map_yaml','goals_yaml'):
        if not scene.get(key):continue
        path=Path(scene[key]);path=(root/path).resolve() if not path.is_absolute() else path.resolve()
        if not path.is_file():raise ValueError('Missing scene contract '+key+': '+str(path))
        scene[key]=str(path)
    for key in ('robot_prim','floor_prim'):
        if not scene[key].startswith('/World/') or '..' in scene[key]:raise ValueError('Explicit absolute World prim required: '+key)
    if profile.get('floor_prim') and profile['floor_prim']!=scene['floor_prim']:raise ValueError('Conflicting runtime and scene floor prim')
    return scene
