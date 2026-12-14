"""Native packet boundaries, wrapped source angles and absence of stale ranges."""
from pathlib import Path
import sys,unittest
from types import SimpleNamespace as S
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from native_scan_adapter import CompletedScan
class ScanBoundaries(unittest.TestCase):
 def packet(self,cycle,ids,dist,done):
  fire=np.array([0,10000000,20000000]);ids=np.array(ids)
  return S(emitterId=ids,timeOffSetNs=fire[ids],timestampNs=cycle*50000000,frameId=cycle,x=np.array([-10.,0.,10.])[ids],z=np.array(dist),scanComplete=done)
 def test_wrapped_usd_pattern_matches_actual_native_angles(self):
  a=CompletedScan([10,0,350],[0,10000000,20000000],20,hold_one_cycle=True)
  self.assertEqual((a.angle_min,a.angle_max),(-10,10))
 def test_partial_start_discarded_and_no_return_is_not_free_space(self):
  a=CompletedScan([10,0,-10],[0,10000000,20000000],20,hold_one_cycle=True)
  self.assertIsNone(a.feed(self.packet(0,[1],[9],True),.05))
  self.assertIsNone(a.feed(self.packet(1,[0],[1],False),.08))
  self.assertIsNone(a.feed(self.packet(1,[2],[3],True),.1))
  b=a.feed(self.packet(2,[1],[2],True),.15)
  self.assertEqual(b['ranges'][0],1);self.assertTrue(np.isnan(b['ranges'][1]));self.assertEqual(b['ranges'][2],3)
  c=a.feed(self.packet(3,[1],[4],True),.2)
  self.assertTrue(np.isnan(c['ranges'][0]));self.assertEqual(c['ranges'][1],2);self.assertTrue(np.isnan(c['ranges'][2]))
  self.assertIsNone(a.feed(self.packet(3,[1],[99],True),.25))
 def test_reset_drops_previous_cycle_and_partial_frame(self):
  a=CompletedScan([10,0,-10],[0,10000000,20000000],20,hold_one_cycle=True)
  a.feed(self.packet(0,[0],[1],True),.05);a.feed(self.packet(1,[0],[1],False),.07);a.reset()
  self.assertIsNone(a.feed(self.packet(9,[1],[2],True),1.))
  self.assertIsNone(a.feed(self.packet(10,[2],[3],True),1.05))
  b=a.feed(self.packet(11,[1],[4],True),1.1)
  self.assertTrue(np.isnan(b['ranges'][0]));self.assertEqual(b['ranges'][2],3)
 def test_late_packet_of_same_cycle_included_without_stale_copy(self):
  a=CompletedScan([10,0,-10],[0,10000000,20000000],20,hold_one_cycle=True)
  a.feed(self.packet(0,[0],[8],True),.05)
  a.feed(self.packet(1,[2],[3],True),.1)
  a.feed(self.packet(1,[0],[1],False),.11)
  b=a.feed(self.packet(2,[1],[2],True),.15)
  self.assertEqual(b['ranges'][0],1);self.assertEqual(b['ranges'][2],3);self.assertTrue(np.isnan(b['ranges'][1]))
  self.assertAlmostEqual(b['first_ray_sim'],.05)
if __name__=='__main__':unittest.main()
