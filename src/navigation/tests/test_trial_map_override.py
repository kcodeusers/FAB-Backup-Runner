"""Profile/map preparation regression only; no Isaac/ROS process is launched."""
import importlib.util,json,sys,tempfile,unittest
from pathlib import Path
from unittest.mock import patch
import yaml

class LaunchIntercepted(RuntimeError):
    pass

class TrialMapOverride(unittest.TestCase):
    def prepare(self,override):
        spec=importlib.util.spec_from_file_location('trial_map_test',Path(__file__).with_name('run_navigation_trial.py'))
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);output=root/'trial'
            args=['run_navigation_trial.py','--output',str(output),'--trial-profile',str(Path(__file__).parent/'config/lidar_two_central_right_hand_speed.json')]
            image=root/'team-map.pgm';image.write_bytes(b'P5\n2 2\n255\n\xff\xff\xff\xff')
            supplied=root/'team-map.yaml';supplied.write_text(yaml.safe_dump(dict(image=image.name,resolution=.15,origin=[0,0,0],negate=0,occupied_thresh=.65,free_thresh=.196)))
            original=supplied.read_bytes()
            if override:args+=['--map-yaml',str(supplied)]
            with patch.object(sys,'argv',args),patch.object(module.subprocess,'Popen',side_effect=LaunchIntercepted('stop before starting Isaac')):
                with self.assertRaises(LaunchIntercepted):module.main()
            main=yaml.safe_load((output/'run/map.yaml').read_text());peer=yaml.safe_load((output/'peers/amr_02/run/map.yaml').read_text())
            self.assertEqual(main,peer)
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
