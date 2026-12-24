import json
import unittest
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np

from contact_sim.recovery_world import RecoveryWorld
from experiments.v60_pilot import pilot
from experiments.v60_design import CONFIG, matrix
from experiments.v60_pilot_review import passed


class Pilot(unittest.TestCase):
    def test_registration(self):
        plan = [{k:str(v) for k,v in r.items()} for r in matrix(json.loads(CONFIG.read_text()))]
        with patch('experiments.v60_pilot.records',return_value=plan):
            groups = pilot()
        with patch('experiments.v60_pilot.records',return_value=plan[:-1]):
            with self.assertRaisesRegex(ValueError,'design changed'):
                pilot()
        self.assertEqual(len(groups),8)
        for group in groups.values():
            self.assertEqual(len(group),48)
            self.assertEqual(sum(r['budget_ms']=='5000' for r in group),12)
            self.assertEqual({r['pilot'] for r in group},{'1'})

    def test_last_tick_and_stop(self):
        w = RecoveryWorld.__new__(RecoveryWorld)
        w.i,w.stop,w.deadline = 0,'',1
        w.m,w.spec = None,None
        w.d = SimpleNamespace(qpos=np.ones(4),qfrc_applied=np.zeros(3))
        w.tr,w.post = np.zeros((1,19)),np.zeros((1,4))
        w.ctl = dict(max_n=12,max_nm=.5)
        for load,reason in [(0,''),(13,'load')]:
            w.i,w.stop = 0,''
            with patch('experiments.yaw_sequence.yaw_step',return_value=(
                    np.zeros(4),np.array([load,0,0,0,0,0]),0)) as step:
                w.step(np.zeros(4))
                self.assertEqual(w.stop,reason)
                np.testing.assert_array_equal(w.post[0],w.d.qpos)
                w.step(np.zeros(4))
                self.assertEqual(w.stop,reason or 'timeout')
                self.assertEqual(step.call_count,1)

    def test_corrupt_digest(self):
        with self.assertRaisesRegex(ValueError,'digest'):
            passed(np.zeros((2,24)),dict(elapsed_ms=2,digest='invalid'),{})
