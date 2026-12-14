"""Profile/map preparation regression only; no Isaac/ROS process is launched."""
import importlib.util,json,sys,tempfile,unittest,os
from pathlib import Path
from unittest.mock import patch
import yaml

class LaunchIntercepted(RuntimeError):
    pass

@unittest.skipUnless(os.environ.get('MECANUM_CANDIDATE_ROOT'),'Explicit local PR33 candidate needed for modern mecanum prepare regression')
class TrialMapOverride(unittest.TestCase):
    def prepare(self,override):
        spec=importlib.util.spec_from_file_location('trial_map_test',Path(__file__).with_name('run_navigation_trial.py'))
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);output=root/'trial'
            profile=json.loads((Path(__file__).parent/'config/mecanum_local_ports.json').read_text())
            profile['test_robot_peers']=[dict(robot_id='amr_02',robot_prim='/World/FABMOVER_02',initial_pose=[0.,1.,0.],stations=profile['stations'])]
            prepared=root/'profile.json';prepared.write_text(json.dumps(profile))
            args=['run_navigation_trial.py','--output',str(output),'--trial-profile',str(prepared),'--runtime-candidate',os.environ['MECANUM_CANDIDATE_ROOT']]
            image=root/'team-map.pgm';image.write_bytes(b'P5\n2 2\n255\n\xff\xff\xff\xff')
            supplied=root/'team-map.yaml';supplied.write_text(yaml.safe_dump(dict(image=image.name,resolution=.15,origin=[0,0,0],negate=0,occupied_thresh=.65,free_thresh=.196)))
            original=supplied.read_bytes()
            if override:args+=['--map-yaml',str(supplied)]
            with patch.object(sys,'argv',args),patch.object(module.subprocess,'Popen',side_effect=LaunchIntercepted('stop before starting Isaac')):
                with self.assertRaises(LaunchIntercepted):module.main()
            main=yaml.safe_load((output/'run/map.yaml').read_text());peer=yaml.safe_load((output/'peers/amr_02/run/map.yaml').read_text())
            self.assertEqual(main,peer)
            actual_cfg=json.loads((output/'profile/config/smoke.json').read_text());self.assertTrue(actual_cfg['asset_runtime']['source_snapshot']);self.assertTrue((Path(actual_cfg['asset_runtime']['root'])/'runtime/work_pose.py').is_file())
            if override:
                self.assertEqual(main['image'],str(image.resolve()))
                self.assertEqual(image.read_bytes(),b'P5\n2 2\n255\n\xff\xff\xff\xff')
            else:
                self.assertTrue((output/'run/fabmover_map.pgm').is_file())
                self.assertEqual((output/'run/fabmover_map.pgm').read_bytes(),(output/'peers/amr_02/run/fabmover_map.pgm').read_bytes())
            self.assertEqual(original,supplied.read_bytes())
    def test_custom_team_map_preserved_for_both_robots(self):self.prepare(True)
    def test_default_fab_map_preserved_for_both_robots(self):self.prepare(False)

if __name__=='__main__':unittest.main()
