"""Read-only FK check of an offline trial work pose; never commands joints."""
import math
import numpy as np
from pxr import Gf, UsdGeom, UsdPhysics


def _local(position, rotation):
    m=Gf.Matrix4d(1);m.SetRotate(Gf.Quatd(rotation).GetNormalized());m.SetTranslateOnly(Gf.Vec3d(position))
    return np.array(m).T


def verify_work_pose(stage, station, port):
    p=station['work_pose_validation']
    if p['status']!='trial_geometry_not_arm_approved':
        raise ValueError('Unexpected work-pose approval status')
    root=p['robot_root'];base=root+'/links/base_link'
    x,y,yaw=station['dock'];c,s=math.cos(yaw),math.sin(yaw)
    T=np.eye(4);T[:3,:3]=[[c,-s,0],[s,c,0],[0,0,1]];T[:3,3]=[x,y,0]
    poses={base:T};angles=p['joint_positions_rad']
    names=['arm_mount','arm_shoulder_pan_joint','arm_shoulder_lift_joint','arm_elbow_joint',
           'arm_wrist_1_joint','arm_wrist_2_joint','arm_wrist_3_joint','adapter_mount','gripper_mount']
    for name in names:
        prim=stage.GetPrimAtPath(root+'/Manipulator/joints/'+name)
        if not prim:raise ValueError('Missing FK joint: '+name)
        j=UsdPhysics.Joint(prim);parent=str(j.GetBody0Rel().GetTargets()[0]);child=str(j.GetBody1Rel().GetTargets()[0])
        delta=np.eye(4)
        if prim.IsA(UsdPhysics.RevoluteJoint):
            r=UsdPhysics.RevoluteJoint(prim);q=angles[name]
            if not math.radians(r.GetLowerLimitAttr().Get())<=q<=math.radians(r.GetUpperLimitAttr().Get()):
                raise ValueError('Work pose joint limit: '+name)
            a=np.eye(3)['XYZ'.index(r.GetAxisAttr().Get())];K=np.array([[0,-a[2],a[1]],[a[2],0,-a[0]],[-a[1],a[0],0]])
            delta[:3,:3]=np.eye(3)+math.sin(q)*K+(1-math.cos(q))*(K@K)
        poses[child]=poses[parent]@_local(j.GetLocalPos0Attr().Get(),j.GetLocalRot0Attr().Get())@delta@np.linalg.inv(_local(j.GetLocalPos1Attr().Get(),j.GetLocalRot1Attr().Get()))
    grip=stage.GetPrimAtPath(root+'/Manipulator/links/gripper_fixed')
    pad=stage.GetPrimAtPath(str(grip.GetPath())+'/collision_current/pad')
    box=UsdGeom.BBoxCache(0,[UsdGeom.Tokens.default_,UsdGeom.Tokens.render,UsdGeom.Tokens.proxy]).ComputeRelativeBound(pad,grip).ComputeAlignedRange()
    lo,hi=np.array(box.GetMin()),np.array(box.GetMax())
    tcp=np.array([(lo[0]+hi[0])/2,lo[1]-p['gripper_gap_m']/2,(lo[2]+hi[2])/2])
    if np.linalg.norm(tcp-np.array(p['tcp_gripper_local_m']))>1e-5:
        raise ValueError('TCP no longer matches the actual pad/gap geometry')
    reference=p['work_target_prim']
    if station['facility_type']=='process_tool' and reference not in port['scene_snapshot_foups']:
        raise ValueError('Grasp target is not the FOUP on the selected tool port')
    if station['facility_type']=='stocker' and reference!=port['prim']:
        raise ValueError('Placement target is not the selected shelf slot')
    ref=stage.GetPrimAtPath(reference)
    if not ref:raise ValueError('Missing work target: '+reference)
    rt=np.array(UsdGeom.XformCache().GetLocalToWorldTransform(ref)).T
    target=(rt@np.r_[p['target_offset_local_m'],1])[:3]
    desired_rotation=rt[:3,:3]@np.array(p['gripper_rotation_in_target_frame'])
    actual=poses[str(grip.GetPath())];predicted=(actual@np.r_[tcp,1])[:3]
    pe=float(np.linalg.norm(predicted-target));relative=desired_rotation.T@actual[:3,:3]
    ae=math.acos(float(np.clip((np.trace(relative)-1)/2,-1,1)))
    if pe>1e-4 or ae>1e-3:raise ValueError('Predicted work TCP misses actual work target')
    return dict(status='PASS',scope='offline trial FK, not actual arm pose or approved grasp',
        target_prim=reference,target_tcp_world_m=target.tolist(),predicted_tcp_world_m=predicted.tolist(),
        mathematical_position_error_m=pe,mathematical_orientation_error_rad=ae,
        q_rad=angles,gripper_gap_m=p['gripper_gap_m'])
