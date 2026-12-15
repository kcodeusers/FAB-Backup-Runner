"""Explicit scene/map pairing; marker goals are never arm docking references."""
from pathlib import Path
import math

DEFAULT=dict(wrapper='isaacpjt/fab_scene/fab_practice_fabmover.usda',environment='isaacpjt/fab_scene/fab_practice_sector.usd',map_yaml='isaacpjt/fab_scene/maps/fabmover_map.yaml',robot_prim='/World/FABMOVER_01',floor_prim='/World/Floor/Slab',map_world_transform='identity_GT_development')

def resolve_scene(repo,profile):
    root=Path(repo).resolve();scene=dict(DEFAULT,**profile.get('scene',{}))
    if scene['map_world_transform']!='identity_GT_development':raise ValueError('Non-identity scene/map transform requires a reviewed localisation adapter')
    composition=scene.get('composition','wrapper')
    if composition not in ('wrapper','environment_robot'):raise ValueError('Unknown scene composition')
    if composition=='environment_robot':
        scene['wrapper']=None
        if not scene.get('robot_asset'):raise ValueError('Explicit robot asset required')
        spawn=scene.get('robot_spawn')
        if not isinstance(spawn,dict):raise ValueError('Explicit robot spawn required')
        p=spawn.get('position_m',[]);q=spawn.get('orientation_wxyz',[])
        if len(p)!=3 or len(q)!=4 or not all(type(v) in (int,float) and math.isfinite(v) for v in p+q):raise ValueError('Finite robot spawn xyz/wxyz required')
        if not math.isclose(sum(v*v for v in q),1.,abs_tol=1e-6):raise ValueError('Normalized robot spawn quaternion required')
    for key in ('wrapper','environment','map_yaml','goals_yaml','robot_asset'):
        if not scene.get(key):continue
        path=Path(scene[key]);path=(root/path).resolve() if not path.is_absolute() else path.resolve()
        if not path.is_file():raise ValueError('Missing scene contract '+key+': '+str(path))
        scene[key]=str(path)
    for key in ('robot_prim','floor_prim'):
        if not scene[key].startswith('/World/') or '..' in scene[key]:raise ValueError('Explicit absolute World prim required: '+key)
    if profile.get('floor_prim') and profile['floor_prim']!=scene['floor_prim']:raise ValueError('Conflicting runtime and scene floor prim')
    return scene


def compose_scene(stage, scene):
    """Compose in a new run layer; never save or edit source USD layers."""
    if scene.get('composition') != 'environment_robot':
        stage.GetRootLayer().subLayerPaths = [scene['wrapper']]
        return
    from pxr import UsdGeom, Gf
    stage.GetRootLayer().subLayerPaths = [scene['environment']]
    stage.SetEditTarget(stage.GetRootLayer())
    if stage.GetPrimAtPath(scene['robot_prim']).IsValid():
        raise ValueError('Environment already contains robot prim; select a combined wrapper')
    robot = UsdGeom.Xform.Define(stage, scene['robot_prim'])
    robot.GetPrim().GetReferences().AddReference(scene['robot_asset'], '/FABMOVER')
    robot.AddTranslateOp().Set(Gf.Vec3d(*scene['robot_spawn']['position_m']))
    q = scene['robot_spawn']['orientation_wxyz']
    robot.AddOrientOp().Set(Gf.Quatf(q[0], Gf.Vec3f(*q[1:])))
