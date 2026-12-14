"""Executor gate regression only; injected observations are not a physical trial."""
from pathlib import Path
import json,sys,tempfile,unittest
import rclpy
from types import SimpleNamespace as NS
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'nav_profile'))
from executor import Executor

class ApproachGate(unittest.TestCase):
    def test_approach_full_pose_gate_cannot_emit_final_arrival(self):
        cfg=json.loads((Path(__file__).resolve().parents[1]/'nav_profile/config/smoke.json').read_text())
        cfg['dock_control']={'refine_approach_pose':True}
        with tempfile.TemporaryDirectory() as d:
            p=Path(d);(p/'config.json').write_text(json.dumps(cfg));rclpy.init();n=None
            try:
                n=Executor(p,config_path=p/'config.json');n.state='DOCKING';clock=[1.];n.now_s=lambda:clock[0]
                def observe(pose,t,v=0.,w=0.):
                    clock[0]=t;n.odom_buffer.append((t,pose,v,w,v));n.tick()
                station=cfg['stations'][0];n.obstacle_guard=NS(check=lambda *args:dict(blocked=True,reason='occupied_braking_sweep'))
                observe(station['approach'],1.);observe(station['approach'],2.)
                self.assertFalse(n.dock_approach_refined);self.assertEqual(n.events,[])
                n.obstacle_guard=NS(check=lambda *args:dict(blocked=False))
                observe(station['approach'],3.);observe(station['approach'],4.)
                self.assertTrue(n.dock_approach_refined);self.assertEqual(n.state,'DOCKING')
                self.assertIsNone(n.arm_started)
                self.assertEqual([x['event']for x in n.events],['approach_pose_refined_stopped'])
                observe(station['dock'],5.,.03)
                self.assertEqual(n.state,'DOCKING')
                observe(station['dock'],6.);observe(station['dock'],7.)
                self.assertEqual(n.state,'ARM_HOLD');self.assertEqual(sum(x['event']=='amr_arrived_docked'for x in n.events),1)
            finally:
                if n:n.log.close();n.destroy_node()
                rclpy.try_shutdown()
if __name__=='__main__':unittest.main()
