"""Future Isaac5.1 entry point. Authored only; NOT RUN during asset delivery.

Default opens the scene paused. --simulate enables physical stepping/sensors;
--ros2 additionally connects real ROS2 messages. No autonomous test trajectory.
"""
from pathlib import Path
import argparse,json,math,time
p=argparse.ArgumentParser();p.add_argument('--simulate',action='store_true');p.add_argument('--ros2',action='store_true');p.add_argument('--headless',action='store_true');p.add_argument('--namespace',default='fabmover_01')
args,_=p.parse_known_args();OUT=Path(__file__).resolve().parents[3]/'isaacpjt/amr_arm'
cfg=json.loads((OUT/'config/robot.json').read_text());sensors=json.loads((OUT/'config/sensors.json').read_text())
if cfg['base'].get('drive')=='mecanum_4wd':raise RuntimeError('Legacy two-wheel sensor runner is incompatible with mecanum. Use navigation_base with an explicit reviewed runtime; do not start both sensor/drive owners.')
cfg['_joint_contract']=json.loads((OUT/'config/joints.json').read_text())
from motion_limiter import MotionLimiter
limiter=MotionLimiter(cfg['base'])
physics_dt=limiter.period
from isaacsim import SimulationApp
app=SimulationApp({'headless':args.headless,'width':1440,'height':1000,'renderer':'RayTracedLighting'})
try:
    import numpy as np
    import omni.usd,omni.ui as ui
    from omni.kit.viewport.utility import get_active_viewport
    ctx=omni.usd.get_context();assert ctx.open_stage(str(OUT/'scene.usda'))
    for _ in range(12):app.update()
    viewport=get_active_viewport()
    if viewport:viewport.set_active_camera('/World/Overview')
    panel=ui.Window('FABMOVER asset status',width=670,height=120)
    with panel.frame:
        with ui.VStack():
            ui.Label('FABMOVER + UR16e + 2FGP20 | TWO LEVELS x 2 / custom80 / Gemini2 / base deck Z=0.435m')
            ui.Label('AUTHORING DELIVERY: runtime/drive/sensors/grasp NOT VALIDATED')
            ui.Label('Four carriers use SIMULATED FIXED TRANSPORT ATTACHMENTS.')
    if args.ros2 and not args.simulate:raise ValueError('--ros2 requires --simulate')
    if not args.simulate:
        import omni.timeline
        omni.timeline.get_timeline_interface().pause()
        while app.is_running():app.update();time.sleep(.02)
    else:
        from isaacsim.core.api import World
        from isaacsim.core.prims import SingleArticulation
        from isaacsim.core.utils.types import ArticulationAction
        from isaacsim.sensors.camera import Camera
        from isaacsim.sensors.rtx import LidarRtx
        if args.ros2:
            from isaacsim.core.utils.extensions import enable_extension
            enable_extension('isaacsim.ros2.bridge')
            for _ in range(10):app.update()
            from ros2_io import ROS2IO
            io=ROS2IO(args.namespace,cfg,sensors)
        else:io=None
        world=World(stage_units_in_meters=1.,physics_dt=physics_dt,rendering_dt=1/60,physics_prim_path='/World/PhysicsScene')
        robot=world.scene.add(SingleArticulation('/World/fabmover_01',name=args.namespace))
        world.reset();names=list(robot.dof_names)
        index=lambda ns:np.array([names.index(n) for n in ns])
        ai=index(cfg['arm']['joint_names']);wi=index(cfg['base']['drive_joint_names']);gi=index([cfg['gripper']['joint']])
        hold=np.array(cfg['arm']['travel_candidate_rad']);gq=.418-cfg['gripper']['initial_gap_m']
        robot.set_joint_positions(hold,joint_indices=ai);robot.set_joint_positions(np.array([gq]),joint_indices=gi)
        prefix=lambda path:path.replace('/FABMOVER','/World/fabmover_01',1)
        cameras={};lidars={}
        for c in sensors['cameras']:
            if not c.get('enabled_in_legacy_bridge',True):continue
            for stream,setting in c['streams'].items():
                camera=Camera(prim_path=prefix(setting['camera_prim']),frequency=15,resolution=(640,360));camera.initialize()
                if stream=='depth':camera.add_distance_to_image_plane_to_frame()
                cameras[(c['id'],stream)]=(camera,setting)
        for c in sensors['lidars']:
            lidar=LidarRtx(prim_path=prefix(c['native_sensor_prim']),name=c['id']);lidar.initialize()
            lidar.attach_annotator('IsaacComputeRTXLidarFlatScan');lidar.attach_annotator('IsaacExtractRTXSensorPointCloudNoAccumulator');lidars[c['id']]=(lidar,c)
        step=0;last_images={};last_lidar={};odom=np.zeros(3)
        while app.is_running():
            if io:io.spin()
            now=float(world.current_time)
            requested_v,requested_w=(io.command(now) if io else (0.,0.))
            v,w=(limiter.fault_zero_request() if io and not io.last_command_valid
                 else limiter.step(requested_v,requested_w))
            r=cfg['base']['wheel_radius_assumption_m'];b=cfg['base']['wheel_track_assumption_m']
            robot.apply_action(ArticulationAction(joint_positions=hold,joint_indices=ai));robot.apply_action(ArticulationAction(joint_positions=np.array([gq]),joint_indices=gi))
            robot.apply_action(ArticulationAction(joint_velocities=np.array([(v-w*b/2)/r,(v+w*b/2)/r]),joint_indices=wi))
            world.step(render=False);step+=1
            velocities=robot.get_joint_velocities()[wi];linear=r*(velocities[0]+velocities[1])/2;angular=r*(velocities[1]-velocities[0])/b
            dt=physics_dt;mid=odom[2]+angular*dt/2;odom+=np.array([linear*math.cos(mid)*dt,linear*math.sin(mid)*dt,angular*dt])
            if step%2:continue
            world.render();now=float(world.current_time)
            if io:io.state(now,odom,float(linear),float(angular),names,robot.get_joint_positions(),robot.get_joint_velocities(),ctx.get_stage())
            for key,(camera,setting) in cameras.items():
                frame=camera.get_current_frame();stamp=float(frame.get('rendering_time',-1))
                if stamp<0 or stamp==last_images.get(key):continue
                if key[1]=='color':data=frame.get('rgb')
                else:data=frame.get('distance_to_image_plane')
                if data is None:continue
                last_images[key]=stamp
                if io:io.image(key[0],key[1],stamp,np.asarray(data),setting)
            for name,(lidar,setting) in lidars.items():
                frame=lidar.get_current_frame();stamp=float(frame.get('rendering_time',-1))
                if stamp<0 or stamp==last_lidar.get(name):continue
                scan=frame.get('IsaacComputeRTXLidarFlatScan')
                if not isinstance(scan,dict) or 'linearDepthData' not in scan:continue
                if not np.asarray(scan['linearDepthData']).size:continue
                last_lidar[name]=stamp
                if io:io.lidar(name,stamp,scan,setting)
        if io:io.close()
finally:app.close()
