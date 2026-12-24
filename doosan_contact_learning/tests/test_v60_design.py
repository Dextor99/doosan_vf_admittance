import itertools
import json
import unittest
from collections import Counter
from dataclasses import replace, fields

from contact_sim.observation_queue import Frame, Decision, project
from experiments.v60_design import CONFIG, matrix

CFG = json.loads(CONFIG.read_text())


class Design(unittest.TestCase):
    def test_balanced(self):
        rows = list(matrix(CFG))
        self.assertEqual(len(rows),5184)
        self.assertEqual(Counter(Counter(r['parent'] for r in rows).values()),{36:144})
        self.assertEqual(len({(r['parent'],r['budget_ms'],r['revisit_latency_ms'],r['policy'])
                              for r in rows}),5184)
        pilot = [r for r in rows if r['pilot']]
        self.assertEqual(len({r['parent'] for r in pilot}),8)
        self.assertEqual(len({(r['family'],r['noise']) for r in pilot}),8)
        for key in ('yaw_deg','shift_mm','mu'):
            self.assertEqual({r[key] for r in pilot},set(CFG[key]))

    def test_prevent_overlap(self):
        for key,value in [('noise',540621),('direction_deg',22.5),('direction_deg',0)]:
            with self.assertRaises(ValueError):
                list(matrix(dict(CFG,**{key:[value,*CFG[key][1:]]})))


def view(frames, stage='A', now=1400, **kwargs):
    return project(frames,stage=stage,now_ms=now,deadline_ms=3800,
                   max_age_ms=CFG['max_age_ms'],**kwargs)


class Causality(unittest.TestCase):
    image = Frame('vision',1,1120,1180,(1.,2.,None))
    new = Frame('vision',2,1880,1940,(None,None,6.),'C')
    probe = Frame('wrench',3,1785,1795,(0.,)*6,'B')

    def test_prefix_and_action(self):
        from experiments.yaw_sequence import decide
        def action(frames):
            r = view(frames).readings[-1]
            return tuple(decide(r.values,'xy',r.arrival_ms,1400,True))
        for future in [[],[self.new],[self.probe,self.new],
                       [replace(self.image,values=(99.,99.,99.),arrival_ms=1401)]]:
            for order in itertools.permutations([self.image,*future]):
                self.assertEqual(view(order),view([self.image]))
                self.assertEqual(action(order),action([self.image]))
        self.assertNotEqual(action([self.image]),action([replace(self.image,values=(2.,1.,None))]))

    def test_no_metadata(self):
        self.assertEqual({f.name for f in fields(Decision)},
                         {'stage','now_ms','remaining_ms','readings'})
        self.assertEqual(view([self.image]),view([replace(self.image,serial=999)]))
        with self.assertRaises(TypeError):
            view([self.image],parent='S1_003')

    def test_stage_mask_and_stop(self):
        early = replace(self.new,sample_ms=1700,arrival_ms=1720)
        self.assertEqual(view([early],'B',1800).readings,())
        self.assertEqual(view([self.new],'C',1939).readings,())
        self.assertEqual(view([self.new],'C',1940).readings[0].values,(None,None,6.))
        self.assertEqual(view([self.new],'C',1940,blind=True).readings,())
        self.assertIsNone(view([self.image],stopped=True))
        self.assertIsNone(view([],now=3800))

    def test_clock_and_duplicates(self):
        corrected = replace(self.image,sample_ms=1220,clock_offset_ms=100)
        self.assertEqual(view([corrected]),view([self.image]))
        late = replace(self.image,arrival_ms=1300)
        self.assertEqual(view([late,self.image]),view([self.image,late]))
        self.assertEqual(view([late,self.image]),view([self.image]))
        for invalid in (replace(self.image,sample_ms=1200),replace(self.image,serial=2),
                        replace(self.image,values=(4.,5.,6.))):
            with self.assertRaises(ValueError):
                view([self.image,invalid])

    def test_four_samples(self):
        a = [replace(self.probe,serial=i,sample_ms=1770+5*i,arrival_ms=1780+5*i)
             for i in range(4)]
        self.assertEqual(len(view(a[::-1],'B',1800).recent_wrench()),4)
        for seq in (a[:-1]+[a[0]],a[:-1]+[replace(a[-1],valid=False)]):
            self.assertFalse(view(seq,'B',1800).recent_wrench())
        self.assertFalse(view(a,'B',1801).recent_wrench())
