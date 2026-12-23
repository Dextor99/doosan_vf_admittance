from copy import deepcopy
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np

from experiments import episode as e
from experiments.endpoints import examples
from policy.episode import Menu, screen
from policy import surface, placement


class EpisodeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = json.loads(e.CONFIG.read_bytes())
        cls.cases = list(e.cases(cls.cfg))

    def test_storage_and_unknown(self):
        with self.assertRaises(ValueError):
            list(e.cases(dict(self.cfg,training=True)))
        menu = screen("peg","B2",None,None,0)
        self.assertEqual(menu.phase,"missing")
        self.assertIsNone(menu.choose(None,None,"B2"))
        self.assertEqual(Menu({"one":1},{},{}).choose(None,None,"B2"),"one")

    def test_order_independent_trajectories_and_later_intervention(self):
        with TemporaryDirectory() as d:
            path = Path(d)
            for case in (self.cases[0],self.cases[3],self.cases[6]):
                with self.subTest(task=case.task):
                    def play(method):
                        result, rows = e.play(case,method,path,10000)
                        e.reconcile([result],rows)
                        e.audit_views(case,method,rows,path/result["views"])
                        with np.load(path/result["steps"]) as a:
                            np.testing.assert_allclose(a["progress"][-1],[result["current"],result["ph"]])
                            self.assertEqual(len(a["following_m"]),len(a["wrench"]))
                        return np.load(path/result["trace"])
                    original = play("B2")
                    baseline = play("B1")
                    def alter(task,method,view,context,index):
                        menu = screen(task,method,view,context,index)
                        if method=="B1" and index==1:
                            # Alter the simulated execution after the decision, not the screen.
                            key = menu.choose(view,context,method)
                            if task=="peg":
                                menu.commands[key] = menu.commands["retreat"]
                            elif task=="surface":
                                menu.commands[key] = surface.MENU["slow" if key!="slow" else "nominal"]
                            else:
                                menu.commands[key] = (0.,0.,0.)
                        return menu
                    with patch.object(e,"screen",alter):
                        self.assertFalse(np.array_equal(play("B1"),baseline))
                    np.testing.assert_array_equal(original,play("B2"))

    def test_zero_execution_and_timeout(self):
        with TemporaryDirectory() as d:
            for i,budget,reason in [(1,10000,"outside_or_penetration"),(2,10000,"empty"),
                                    (0,0,"decision_timeout")]:
                result, rows = e.play(self.cases[i],"B2",Path(d),budget)
                self.assertEqual(result["elapsed_s"],0)
                self.assertEqual(result["exit_reason"],reason)
                self.assertEqual(len(rows), int(i!=1))
                self.assertFalse(any(r["executed"] for r in rows))
                self.assertEqual(result["ph"],result["p0"])
                if rows:
                    with self.assertRaises(ValueError):
                        e.reconcile([result],rows+rows)

    def test_nominal_keeps_residual_and_full_matches_legacy(self):
        for case in (self.cases[3],self.cases[6]):
            env = e.Tool(case)
            view = env.view()
            original = deepcopy(view)
            cfg, model = case.context
            full = screen(case.task,"B2",view,case.context,0)
            nominal = screen(case.task,"B1",view,case.context,0)
            self.assertLessEqual(full.commands.keys(),nominal.commands.keys())
            if case.task=="surface":
                legacy = surface.decisions(view,model,cfg)[1]
                # Only the position half-width should exclude every action here.
                view["vision"]["values"][-1]["half_width_m"][1]=.01
                self.assertFalse(screen(case.task,"B2",view,case.context,0).commands)
                self.assertTrue(screen(case.task,"B1",view,case.context,0).commands)
            else:
                legacy = placement.decide(view,cfg,model)[1]
            self.assertEqual(full.choose(original,case.context,"B2"),legacy["B2"])
            self.assertEqual(env.view(),original)
            large = dict(model,radius=np.ones(2)*10)
            self.assertFalse(screen(case.task,"B1",original,(cfg,large),0).commands)

    def test_future_and_missing(self):
        for case in (self.cases[3],self.cases[6]):
            env = e.Tool(case)
            before = env.view()
            for messages in env.run.messages.values():
                for msg in messages:
                    if msg["received"]>env.step:
                        msg["value"] = {}
            self.assertEqual(before,env.view())
            env.run.messages["vision"].clear()
            self.assertIsNone(env.view())

    def test_concurrent_exits_and_counterexamples(self):
        data = examples(json.loads((e.ROOT/"configs/endpoints.json").read_bytes()))
        self.assertEqual(e.terminal(data["peg_held"],"overload",True),["overload","completed"])
        self.assertEqual(e.terminal(data["peg_withdrawn"])[0],"withdrawn")
        self.assertEqual(e.terminal(data["surface_jump"],last=True)[0],"timeout")
        self.assertEqual(data["surface_repeat"]["ph"],1)
        self.assertLess(data["surface_lost"]["ph"],1)
        self.assertFalse(data["placement_wrong"]["constrained"])
        self.assertEqual(e.terminal(data["placement_held"]),["constrained"])
        self.assertEqual(e.terminal(data["placement_drop"])[0],"unstable_release")

    def test_no_contact_and_sustained_overload(self):
        from tasks.endpoints import surface, SurfacePoint
        for contact, failure in ((False,""), (True,"overload")):
            points = [SurfacePoint(i*.00001,0.,(0.,0.,1.),(0.,0.,.8),contact,failure)
                      for i in range(1001)]
            result = surface(points,self.cases[3].endpoint,.00025)
            self.assertEqual(e.terminal(result,last=True)[0],failure or "timeout")
            self.assertEqual(result["ph"],0.)
            self.assertFalse(result["completed"])

    def test_pair_accounting(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp)
            episodes, decisions = [], []
            for method in ("B1","B2"):
                ep, part = e.play(self.cases[2],method,path,10000)
                episodes.append(ep)
                decisions.extend(part)
            e.reconcile(episodes,decisions)
            pair, = e.paired(episodes,decisions,path)
            self.assertEqual(pair["shared_prefixes"],1)
            self.assertEqual(pair["first_disagreement"],0)
            decisions[0]["cutoff_step"] += 1
            with self.assertRaises(ValueError):
                list(e.paired(episodes,decisions,path))
