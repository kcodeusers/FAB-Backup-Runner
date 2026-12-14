"""Regression: user profile values must reach the generated Nav2 configuration."""
import importlib.util,json,os,shutil,tempfile,unittest
from pathlib import Path
from unittest.mock import patch
import yaml

@unittest.skipUnless(importlib.util.find_spec('launch_ros'),'Source ROS 2 to verify launch profiles')
class LaunchProfile(unittest.TestCase):
    def generate(self,scale,normal_wait=False):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);(root/'config').mkdir();run=root/'run';run.mkdir()
            source=Path(__file__).parent/'nav_profile/navigation.launch.py';shutil.copyfile(source,root/'navigation.launch.py')
            controller={} if scale is None else {'ObstacleFootprint.scale':scale}
            cfg=dict(normal_planner_wait=dict(enabled=normal_wait),robot_id='amr_02',footprint_m=[[.619,.384],[.619,-.384],[-1.192,-.384],[-1.192,.384]],lidar=dict(enabled=True,obstacle_range_m=dict(value=7.)),navigation=dict(full_footprint=True,controller=controller,local_costmap=dict(inflation_layer=dict(inflation_radius=1.7,cost_scaling_factor=1.))))
            (root/'config/smoke.json').write_text(json.dumps(cfg));spec=importlib.util.spec_from_file_location('trial_launch_profile',root/'navigation.launch.py');module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
            with patch.dict(os.environ,{'AMR_RUN_DIR':str(run)}):module.generate_launch_description()
            return yaml.safe_load((run/'nav2.yaml').read_text())['amr_02']
    def test_critic_override_namespace_and_plugin_defaults_are_retained(self):
        p=self.generate(.37);c=p['controller_server']['ros__parameters']['FollowPath'];self.assertEqual(c['ObstacleFootprint.scale'],.37);self.assertEqual(c['critics'].count('ObstacleFootprint'),1)
        m=p['local_costmap']['local_costmap']['ros__parameters'];self.assertEqual(m['inflation_layer']['plugin'],'nav2_costmap_2d::InflationLayer');self.assertEqual(m['inflation_layer']['inflation_radius'],1.7);self.assertEqual(m['obstacle_layer']['front']['topic'],'/amr_02/lidar_front/scan');self.assertEqual(m['obstacle_layer']['front']['obstacle_max_range'],7.)
    def test_optional_patience_uses_only_wait_and_preserves_final_command_type(self):
        p=self.generate(1.,True);b=p['behavior_server']['ros__parameters'];self.assertEqual(b['behavior_plugins'],['wait']);self.assertEqual(b['wait']['plugin'],'nav2_behaviors::Wait');self.assertFalse(b['enable_stamped_cmd_vel']);self.assertTrue(p['controller_server']['ros__parameters']['publish_zero_velocity']);self.assertTrue(p['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'].endswith('navigation_wait.xml'))
    def test_patience_gate_is_only_no_valid_path_and_original_tree_stays_default(self):
        import xml.etree.ElementTree as ET
        from nav2_msgs.action import ComputePathToPose
        tree=ET.parse(Path(__file__).parent/'nav_profile/config/navigation_wait.xml');condition=tree.find('.//ScriptCondition');self.assertEqual(condition.attrib['code'],f'compute_path_error_code == {ComputePathToPose.Result.NO_VALID_PATH}');self.assertEqual(len(tree.findall('.//Wait')),1);self.assertFalse(tree.findall('.//BackUp'));self.assertFalse(tree.findall('.//Spin'));self.assertTrue(self.generate(None)['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'].endswith('navigation.xml'))
    def test_unspecified_critic_retains_previous_trial_default(self):self.assertEqual(self.generate(None)['controller_server']['ros__parameters']['FollowPath']['ObstacleFootprint.scale'],.02)
if __name__=='__main__':unittest.main()
