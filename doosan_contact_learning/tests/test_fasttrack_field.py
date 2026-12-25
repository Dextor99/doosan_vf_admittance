import unittest
from experiments.fasttrack_field import DOCS, read, validate
from experiments.fasttrack_shadow import replay
from policy.fasttrack import Prefix
from policy.recovery_baselines import Rules


class NoCommands(unittest.TestCase):
    def test_template(self):
        rows = read(DOCS/'V60/Doosan_D_Pilot_36.csv')
        ab = validate(rows)
        self.assertEqual(len(ab),24)
        self.assertEqual([r['方法编号'] for r in ab],
                         [r['方法编号'] for r in rows if r['方法编号']!='C'])
        rows[0]['状态']='已启动'
        with self.assertRaises(ValueError):
            validate(rows)

    def test_replay(self):
        obs = Prefix((1,2,3),(0,0,0))
        ages = dict(vision=500,wrench=30,tracking=30)
        image = dict(source='vision',sample_ms=1120,arrival_ms=1180,stage='A',values=obs.vision)
        event = dict(stage='A',use=1400,commit=1405,kind='look',delta=[0,0,0],readings=[image])
        def check(log):
            return replay(obs,{},Rules(240),4200,ages,log)
        self.assertEqual(check([event]),['look'])
        stopped = dict(event,commit=None)
        self.assertEqual(check([stopped]),['stopped'])
        for bad in ([],[stopped,event],[dict(event,readings=[])],[dict(event,commit=1404)],
                    [dict(event,readings=[dict(image,arrival_ms=1410)])],
                    [dict(event,kind='probe')],[event,event]):
            with self.assertRaises(ValueError):
                check(bad)
