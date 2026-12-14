"""Opt-in contact trial, not a measured tyre or an approved scene default.

Keep source layers immutable. Radius, width, joints, mass and max torque stay
unchanged; use native cylinder / static mesh contacts and SI wheel damping 500.
"""
import math


def apply(stage, robot_path='/World/FABMOVER_01', floor_override=True):
    from pxr import UsdGeom, UsdPhysics, UsdShade, Gf
    for side in ['left', 'right']:
        path=f'{robot_path}/links/{side}_wheel/collision/'
        old=stage.GetPrimAtPath(path+'tire')
        material=old.GetRelationship('material:binding:physics').GetTargets()
        assert material, 'Existing tyre material must be retained'
        old.SetActive(False)
        shape=UsdGeom.Cylinder.Define(stage,path+'diagnostic_tire')
        shape.CreateRadiusAttr(.1)
        shape.CreateHeightAttr(.045)
        shape.CreateAxisAttr('Y')
        shape.CreateVisibilityAttr('invisible')
        UsdPhysics.CollisionAPI.Apply(shape.GetPrim())
        UsdShade.MaterialBindingAPI.Apply(shape.GetPrim())
        shape.GetPrim().CreateRelationship('material:binding:physics').SetTargets(material)
        joint=stage.GetPrimAtPath(f'{robot_path}/joints/{side}_wheel_joint')
        UsdPhysics.DriveAPI(joint,'angular').GetDampingAttr().Set(500*math.pi/180)
    if not floor_override:return
    floor=stage.GetPrimAtPath('/World/Floor/Slab')
    assert floor.IsA(UsdGeom.Cube), 'Trial expects the supplied unmodified cube floor'
    half=UsdGeom.Cube(floor).GetSizeAttr().Get()/2
    floor.SetTypeName('Mesh')
    mesh=UsdGeom.Mesh(floor)
    mesh.CreatePointsAttr([Gf.Vec3f(x*half,y*half,z*half) for x,y,z in
        [(-1,-1,-1),(1,-1,-1),(1,1,-1),(-1,1,-1),(-1,-1,1),(1,-1,1),(1,1,1),(-1,1,1)]])
    mesh.CreateFaceVertexCountsAttr([4]*6)
    mesh.CreateFaceVertexIndicesAttr([0,3,2,1,4,5,6,7,0,1,5,4,1,2,6,5,2,3,7,6,3,0,4,7])
    mesh.CreateSubdivisionSchemeAttr('none')
    UsdPhysics.MeshCollisionAPI.Apply(floor).CreateApproximationAttr('none')
