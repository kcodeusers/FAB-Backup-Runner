"""Read-only USD station/port inspection using user-approved semantic aliases.

USD prim names remain untouched. Slot occupancy is a scene snapshot, not fleet
or manipulation state. Empty-robot docking poses are not arm-approved poses.
"""
import hashlib
import math
from pathlib import Path
from pxr import Usd, UsdGeom


def inspect_catalog(stage, definition, stations=()):
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(),
        [UsdGeom.Tokens.default_, UsdGeom.Tokens.render, UsdGeom.Tokens.proxy])
    transforms = UsdGeom.XformCache()
    facilities = {}
    foup_root = stage.GetPrimAtPath('/World/FOUPs')
    foups = [(str(p.GetPath()), list(transforms.GetLocalToWorldTransform(p).ExtractTranslation()))
             for p in foup_root.GetChildren()] if foup_root else []

    def bounds(prim):
        box = cache.ComputeWorldBound(prim).ComputeAlignedRange()
        if box.IsEmpty():
            return None
        return [list(box.GetMin()), list(box.GetMax())]

    for item in definition['facilities']:
        prim = stage.GetPrimAtPath(item['prim'])
        if not prim:
            raise ValueError('Missing facility: '+item['prim'])
        ports = []
        for name in item['ports']:
            port = stage.GetPrimAtPath(item['prim']+'/'+name)
            if not port:
                raise ValueError('Missing port: '+item['prim']+'/'+name)
            if item['kind'] == 'process_tool':
                surface = stage.GetPrimAtPath(str(port.GetPath())+'/Plate')
                if not surface:
                    raise ValueError('Missing port Plate: '+str(port.GetPath()))
                surface_bounds = bounds(surface)
                lo, hi = surface_bounds
                position = [(lo[0]+hi[0])/2, (lo[1]+hi[1])/2, hi[2]]
                source = 'Plate world bounding box XY center / upper surface Z'
            else:
                position = list(transforms.GetLocalToWorldTransform(port).ExtractTranslation())
                surface_bounds = None
                source = 'authored Slot Xform world translation (FOUP base target)'
            occupants = [path for path, p in foups if math.dist(p, position) < .02]
            ports.append(dict(port_id=name, prim=str(port.GetPath()),
                position_world_m=position, position_basis=source,
                surface_bounds_world_m=surface_bounds,
                scene_snapshot_foups=occupants,
                scene_snapshot_empty=not occupants))
        facilities[item['facility_id']] = dict(**item,
            bounds_world_m=bounds(prim), port_details=ports)

    # Check the spatial order behind the aliases, independently of prim names.
    tools = [facilities[f'tool{i}'] for i in range(1,5)]
    north = [facilities[f's{i}'] for i in range(1,4)]
    east = [facilities[f's{i}'] for i in range(4,9)]
    def center(item, axis):
        lo, hi = item['bounds_world_m']
        return (lo[axis]+hi[axis])/2
    assert all(center(a,1)>center(b,1) for a,b in zip(tools,tools[1:])), 'tool order'
    assert all(center(a,0)<center(b,0) for a,b in zip(north,north[1:])), 'north shelf order'
    assert all(center(a,1)>center(b,1) for a,b in zip(east,east[1:])), 'east shelf order'

    selected = []
    for station in stations:
        facility = facilities[station['facility_id']]
        if station['facility_type'] != facility['kind']:
            raise ValueError('Facility kind mismatch: '+station['station_id'])
        port = next((p for p in facility['port_details'] if p['port_id']==station['port_id']),None)
        if port is None or station['reference_prim'] != port['prim']:
            raise ValueError('Station/port mismatch: '+station['station_id'])
        if station['fixture_prim'] != facility['prim'] or station['frame_id'] != 'map':
            raise ValueError('Station fixture/frame mismatch: '+station['station_id'])
        if station.get('require_scene_empty',False) and not port['scene_snapshot_empty']:
            raise ValueError('Selected shelf slot is occupied: '+port['prim'])
        nx, ny = facility['service_outward_xy']
        x, y, _ = port['position_world_m']
        dx, dy, yaw = station['dock']
        ax, ay, _ = station['approach']
        if station.get('front_docking_required', False):
            front_yaw = math.atan2(ny, nx)
            yaw_error = math.atan2(math.sin(yaw-front_yaw), math.cos(yaw-front_yaw))
            if abs(yaw_error)>1e-5 or abs((dx-x)*ny-(dy-y)*nx)>1e-5:
                raise ValueError('Front docking direction/port centerline mismatch: '+station['station_id'])
        # Numeric alignment only, not a physical docking tolerance contract.
        work_check=None
        if station.get('work_pose_validation'):
            from docking_pose_check import verify_work_pose
            work_check=verify_work_pose(stage,station,port)
        elif abs((dx-x)*ny-(dy-y)*nx)>1e-5:
            raise ValueError('Dock center lacks a matching work TCP validation: '+station['station_id'])
        if (dx-x)*nx+(dy-y)*ny<=0:
            raise ValueError('Dock is not in front of port: '+station['station_id'])
        if (ax-dx)*nx+(ay-dy)*ny<=0:
            raise ValueError('Approach is not outside dock: '+station['station_id'])
        if station.get('dock_direction',1)==-1:
            if abs(math.atan2(math.sin(yaw-math.atan2(ay-dy,ax-dx)),math.cos(yaw-math.atan2(ay-dy,ax-dx))))>1e-5:
                raise ValueError('Reverse dock orientation mismatch: '+station['station_id'])
        selected.append(dict(station_id=station['station_id'], facility_id=station['facility_id'],
            facility_type=facility['kind'], fixture_prim=facility['prim'], **port,
            approach=station['approach'], dock=station['dock'],
            pose_status='empty_robot_geometry_not_arm_approved',work_pose_check=work_check))
    scene_name = Path(definition['scene_file']).name
    scene = next((Path(layer.realPath) for layer in stage.GetUsedLayers()
                  if layer.realPath and Path(layer.realPath).name == scene_name),None)
    return dict(status='PASS', basis='explicit user aliases checked against actual USD geometry',
        source_scene_sha256=hashlib.sha256(scene.read_bytes()).hexdigest() if scene and scene.is_file() else None,
        facilities=list(facilities.values()), selected=selected,
        occupancy_scope='authored scene snapshot; not runtime arm/fleet load state',
        port_matching_radius_m=.02)
