"""Native RTX sensor attachment to the existing Isaac Task/Bridge, no drive loop.

The scan adapter is triggered by actual native GMO scanComplete; no timer copies
or GT obstacle points are published. Metadata and wall/sim times are diagnostics.
"""
import json,time
from pathlib import Path
import numpy as np
from pxr import UsdGeom
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster
from sensor_msgs.msg import JointState

import omni.replicator.core as rep

class GmoAudit(rep.Writer):
    """Native payload audit with an optional real-scan adapter; no independent clock."""
    def __init__(self,path,consumer=None,require_synced_snapshot=False):
        self.require_synced_snapshot=require_synced_snapshot
        self.consumer=consumer
        self.annotators=['GenericModelOutput'];self.f=path.open('w');self.last=None;self.seen=set()
    def write(self,data):
        if self.require_synced_snapshot and not data.get('_readback_synced',False):return
        from isaacsim.sensors.rtx import get_gmo_data
        payload=data.get('GenericModelOutput')
        if isinstance(payload,dict):payload=payload.get('data')
        if payload is None or np.asarray(payload).size==0:return
        try:
            # Own the raw byte buffer before reading any header/array views.
            payload=np.asarray(payload).copy()
            g=get_gmo_data(payload)
            if g.magicNumber!=0x4E474D4F or not g.numElements:return
            key=(int(g.frameId),int(g.timestampNs))
            if key in self.seen:return
            self.seen.add(key)
            if len(self.seen)>4096:self.seen={k for k in self.seen if k[0]>key[0]-1024}
            self.last=key
            row=dict(frame_id=key[0],native_timestamp_ns=key[1],num_elements=int(g.numElements),wall=time.monotonic(),coords_type=str(g.elementsCoordsType),aux_type=str(g.auxType))
            for name in ['scanComplete','timeOffSetNs','tickId','emitterId']:
                a=getattr(g,name,None)
                if a is None:row[name]=None;continue
                a=np.asarray(a)
                row[name]=dict(shape=list(a.shape),min=float(a.min()) if a.size else None,max=float(a.max()) if a.size else None,head=a.ravel()[:8].tolist())
            row['parser_returns_class']=isinstance(g,type);row['parser_type']=str(type(g));row['payload_shape']=list(payload.shape);row['payload_dtype']=str(payload.dtype)
            row['xyz_head']=[np.asarray(getattr(g,n)).ravel()[:8].tolist() for n in ['x','y','z']]
            self.f.write(json.dumps(row)+'\n');self.f.flush()
            if self.consumer:self.consumer(g,data.get('reference_time'),row['wall'])
        except Exception as e:
            self.f.write(json.dumps(dict(audit_error=str(e),keys=list(data)))+'\n');self.f.flush()
    def close(self):self.detach();self.f.close()

class NativeLidar:
    def __init__(self,stage,robot_root,bridge,asset,out,settings):
        from isaacsim.sensors.rtx import LidarRtx
        self.sync_readback=settings.get('synchronize_cuda_readback',False);self.poll_snapshot=settings.get('after_render_snapshot',False) or self.sync_readback;
        if self.sync_readback:
            import warp as wp
            wp.init()
        self.bridge=bridge;self.out=out;self.entries=[];self.meta={};self.audits=[];self.adapters=[]
        self.log=(out/'native_lidar.jsonl').open('w');self.static=StaticTransformBroadcaster(bridge.node)
        self.joints=bridge.node.create_publisher(JointState,'joint_states',10)
        self.completed=(out/'lidar_completed_scans.jsonl').open('w')
        definition=json.loads((asset/'config/sensors.json').read_text())
        cache=UsdGeom.XformCache();base=stage.GetPrimAtPath(robot_root+'/links/base_link')
        base_inv=cache.GetLocalToWorldTransform(base).GetInverse();transforms=[]
        qos=json.dumps(dict(history='keepLast',depth=5,reliability='bestEffort',durability='volatile',deadline=0.,lifespan=0.,liveliness='systemDefault',leaseDuration=0.))
        for spec in definition['lidars']:
            assert spec['native_sensor_prim'].startswith('/FABMOVER/')
            path=robot_root+spec['native_sensor_prim'][len('/FABMOVER'):]
            prim=stage.GetPrimAtPath(path)
            if not prim or prim.GetTypeName()!='OmniLidar':raise ValueError('Missing native LiDAR: '+path)
            if settings.get('derive_valid_azimuth_from_emitters',False):
                angles=np.asarray(prim.GetAttribute('omni:sensor:Core:emitterState:s001:azimuthDeg').Get())
                prim.GetAttribute('omni:sensor:Core:validStartAzimuthDeg').Set(float(angles.min()))
                prim.GetAttribute('omni:sensor:Core:validEndAzimuthDeg').Set(float(angles.max()))
            sensor=LidarRtx(prim_path=path,name=bridge.ns+'_'+spec['id'])
            # The native writer owns the SDG FlatScan graph. Do not also attach
            # a Python acquisition callback/annotator polling the same buffers.
            backend=settings.get('scan_backend','native_flat')
            if backend=='native_flat' or settings.get('flat_reference',False):
                topic=spec['id']+('/scan' if backend=='native_flat' else '/scan_flat_reference')
                sensor.attach_writer('RtxLidarROS2PublishLaserScan',frameId=bridge.ns+'/'+spec['frame'],nodeNamespace='/'+bridge.ns,topicName=topic,queueSize=5,qosProfile=qos)
            if backend=='gmo_completed_scan':
                from native_scan_adapter import CompletedScan
                from sensor_msgs.msg import LaserScan
                from rclpy.qos import qos_profile_sensor_data
                from isaacsim.core.simulation_manager import _simulation_manager
                adapter=CompletedScan(prim.GetAttribute('omni:sensor:Core:emitterState:s001:azimuthDeg').Get(),prim.GetAttribute('omni:sensor:Core:emitterState:s001:fireTimeNs').Get(),prim.GetAttribute('omni:sensor:Core:scanRateBaseHz').Get(),hold_one_cycle=settings.get('hold_one_native_cycle',False))
                self.adapters.append(adapter)
                publisher=bridge.node.create_publisher(LaserScan,spec['id']+'/scan',qos_profile_sensor_data)
                manager=_simulation_manager.acquire_simulation_manager_interface()
                def convert(g,writer_ref,native_event_wall,adapter=adapter,publisher=publisher,spec=spec,manager=manager):
                    import omni.graph.core as og
                    node=og.Controller().node('/Render/PostProcess/SDGPipeline/PostProcessDispatcher')
                    ref=writer_ref or (node.get_attribute('outputs:referenceTimeNumerator').get(),node.get_attribute('outputs:referenceTimeDenominator').get())
                    end=float(manager.get_simulation_time_at_time(ref))
                    scan=adapter.feed(g,end)
                    if scan is None or scan['first_ray_sim']<0:return
                    msg=LaserScan();t=scan['first_ray_sim'];msg.header.stamp.sec=int(t);msg.header.stamp.nanosec=int((t-int(t))*1e9);msg.header.frame_id=bridge.ns+'/'+spec['frame']
                    msg.angle_min=float(np.radians(adapter.angle_min));msg.angle_max=float(np.radians(adapter.angle_max));msg.angle_increment=float(np.radians(adapter.angle_step));msg.scan_time=scan['scan_time'];msg.time_increment=scan['time_increment'];msg.range_min=.05;msg.range_max=64.
                    values=scan.pop('ranges');values[~np.isfinite(values)|(values<msg.range_min)|(values>msg.range_max)]=np.nan;msg.ranges=values.astype(np.float32).tolist();publish_call_wall=time.monotonic();publisher.publish(msg);publish_return_wall=time.monotonic()
                    scan.update(sensor=spec['id'],native_completed_event_wall=native_event_wall,publish_call_wall=publish_call_wall,publish_return_wall=publish_return_wall,completed_sim=end,ready_wall=time.monotonic(),valid_rays=int(np.isfinite(values).sum()),time_mapping='native cycle boundary to SDG simulation capture time; frame alignment uncertainty requires measurement')
                    self.completed.write(json.dumps(scan)+'\n');self.completed.flush()
                audit=GmoAudit(out/(spec['id']+'_gmo.jsonl'),convert,require_synced_snapshot=self.sync_readback);audit.attach([sensor.get_render_product_path()]);self.audits.append(audit)
            if settings.get('gmo_audit',False) and backend!='gmo_completed_scan':
                audit=GmoAudit(out/(spec['id']+'_gmo.jsonl'));audit.attach([sensor.get_render_product_path()]);self.audits.append(audit)
            relative=cache.GetLocalToWorldTransform(prim)*base_inv
            q=relative.ExtractRotationQuat();xyz=relative.ExtractTranslation();im=q.GetImaginary()
            msg=TransformStamped();msg.header.frame_id=bridge.ns+'/base_link';msg.child_frame_id=bridge.ns+'/'+spec['frame']
            msg.transform.translation.x,msg.transform.translation.y,msg.transform.translation.z=map(float,xyz)
            msg.transform.rotation.w=float(q.GetReal());msg.transform.rotation.x,msg.transform.rotation.y,msg.transform.rotation.z=map(float,im)
            transforms.append(msg)
            attrs={a.GetName():str(a.Get()) for a in prim.GetAttributes() if any(k in a.GetName().lower() for k in ['scanrate','nearrange','farrange','emitter','outputframe','validstart','validend','tickrate','reportrate','scantype'])}
            self.meta[spec['id']]=dict(prim=path,render_product=sensor.get_render_product_path(),frame=msg.child_frame_id,base_T_native=np.array(relative).T.tolist(),authored=attrs,writer=backend,requested_hz=20,measured_hz=None)
            self.entries.append((spec,sensor))
        self.static.sendTransform(transforms)
        self.metadata=dict(robot_root=robot_root,position_mode='simulator_ground_truth_navigation_with_native_lidar_obstacles',clock_owner='this existing Bridge' if bridge.clock_pub is not None else 'scene primary Bridge; this robot does not publish clock',sensors=self.meta,readback_mode='cuda_synchronized_post_render' if self.sync_readback else 'SDG_writer_event',camera_streaming='excluded_AI_CV_scope',ray_time='native fireTimeNs/timeOffSetNs accumulation; moving-world deskew not validated')
        import sys,os,rclpy,sensor_msgs
        self.metadata['actual_runtime']=dict(python=sys.version,rclpy_path=rclpy.__file__,sensor_msgs_path=sensor_msgs.__file__,ros_distro=os.environ.get('ROS_DISTRO'),sdk_lidar_cpu_buffer_setting=settings.get('cpu_lidar_buffer',False))
        (out/'native_sensor_setup.json').write_text(json.dumps(self.metadata,indent=2)+'\n')
        self.last_meta=-1.
    def reset(self):
        self.last_meta=-1.
        for adapter in self.adapters:adapter.reset()
        for audit in self.audits:audit.last=None;audit.seen.clear()
    def update(self,t,robot,names):
        if self.poll_snapshot:
            import omni.graph.core as og
            node=og.Controller().node('/Render/PostProcess/SDGPipeline/PostProcessDispatcher')
            ref=(node.get_attribute('outputs:referenceTimeNumerator').get(),node.get_attribute('outputs:referenceTimeDenominator').get())
            sync_start=time.monotonic()
            if self.sync_readback:
                import warp as wp
                wp.synchronize_device('cuda:0')
            for audit in self.audits:
                for annotator in audit.get_attached_annotators():
                    payload=annotator.get_data(do_array_copy=True)
                    if self.sync_readback:wp.synchronize_device('cuda:0')
                    audit.write({'GenericModelOutput':payload,'reference_time':ref,'_readback_synced':self.sync_readback})
            if self.sync_readback:self.log.write(json.dumps(dict(kind='cuda_readback',sim_read=t,wall_duration_s=time.monotonic()-sync_start))+'\n')
        if t-self.last_meta>=1.:
            for spec,sensor in self.entries:
                frame=sensor.get_current_frame();data=frame.get('IsaacComputeRTXLidarFlatScan',{})
                row=dict(sim_read=t,wall_read=time.monotonic(),sensor=spec['id'],rendering_time=frame.get('rendering_time'),rendering_frame=frame.get('rendering_frame'))
                row['sampling_scope']='no Python cache polling; native completed-scan writer and ROS probe are authoritative'
                import omni.graph.core as og
                node=og.Controller().node('/Render/PostProcess/SDGPipeline/PostProcessDispatcher')
                row['sdg_reference']=[node.get_attribute('outputs:referenceTimeNumerator').get(),node.get_attribute('outputs:referenceTimeDenominator').get()]
                self.log.write(json.dumps(row)+'\n');self.log.flush()
            graph={}
            for topic in ['/clock','/'+self.bridge.ns+'/cmd_vel','/'+self.bridge.ns+'/cmd_vel_nav','/'+self.bridge.ns+'/joint_states']:
                try:graph[topic]=[dict(node=x.node_name,namespace=x.node_namespace,type=x.topic_type) for x in self.bridge.node.get_publishers_info_by_topic(topic)]
                except Exception as exc:graph[topic]=dict(observation_error=str(exc))
            self.log.write(json.dumps(dict(kind='runtime_graph',sim_read=t,publishers=graph,scope='mature existing Bridge node discovery, diagnostic only'))+'\n');self.log.flush()
            self.last_meta=t
        msg=JointState();msg.header.stamp.sec=int(t);msg.header.stamp.nanosec=int((t-int(t))*1e9);msg.header.frame_id=self.bridge.ns+'/base_link';msg.name=names;msg.position=list(map(float,robot.get_joint_positions()));msg.velocity=list(map(float,robot.get_joint_velocities()));self.joints.publish(msg)
    def close(self):
        for audit in self.audits:audit.close()
        for _,sensor in self.entries:sensor.detach_all_writers();sensor.detach_all_annotators()
        self.log.close();self.completed.close()
