import ast
from pathlib import Path
from types import SimpleNamespace as N
import unittest
import numpy as np

REPO=Path(__file__).resolve().parents[3]

class FleetPayloadSupport(unittest.TestCase):
    def hook(self):
        path=REPO/'isaacpjt/scenarios/integration_1st/isaac/integrated_main.py'
        tree=ast.parse(path.read_text());cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='ArmHook')
        env=dict(np=np, T_pose=lambda p,q: p, NB=N(MECANUM=True))
        exec(compile(ast.Module(body=[cls],type_ignores=[]),str(path),'exec'),env)
        h=object.__new__(env['ArmHook']);h.attached={};h.rack={};h.foups={}
        h.base=N(get_world_pose=lambda:(np.eye(4),None))
        h.world=N(stage=N(GetPrimAtPath=lambda path:N(IsValid=lambda:True,IsActive=lambda:True)))
        return h
    def test_gripped_or_shifted_payload_cannot_authorize_departure(self):
        h=self.hook();self.assertTrue(h.payload_is_supported())
        h.attached={'p1':np.eye(4)};self.assertFalse(h.payload_is_supported());h.attached={}
        h.rack={'p1':np.eye(4)};actual=np.eye(4)
        h.foups={'p1':N(get_world_pose=lambda:(actual,None))}
        self.assertTrue(h.payload_is_supported())
        actual[0,3]=.02;self.assertFalse(h.payload_is_supported())
        actual[0,3]=float('nan');self.assertFalse(h.payload_is_supported())
        actual[0,3]=float('inf');self.assertFalse(h.payload_is_supported())
        actual[0,3]=0.;h.rack['p1'][1,3]=float('nan');self.assertFalse(h.payload_is_supported())
        h.rack['p1']=np.eye(4)
        actual[:3,:3]=[[0.,-1.,0.],[1.,0.,0.],[0.,0.,1.]]
        self.assertFalse(h.payload_is_supported())

if __name__=='__main__':unittest.main(verbosity=2)
