"""Small deterministic tests for the public-snapshot audit."""
import unittest
import itertools

from contact_sim.observation_queue import Decision, Reading
from experiments.v60_b04_audit import history_rules, intervention, static_gaps
from policy.recovery_baselines import Rules, choose


class ReviewCases(unittest.TestCase):
    def test_prior(self):
        self.assertEqual(history_rules(), Rules(240))

    def test_crossed_commands(self):
        img = Reading('vision', 1500, 1560, (-1.5, 0., 4.), 'C')
        d = Decision('C', 1560, 2000, (img,))
        for name, expected in [('44', (0, 0, -6)), ('45', (0, 0, -3)),
                               ('54', (1.125, 0, -6)), ('55', (1.125, 0, -3))]:
            self.assertEqual(intervention(name)('B4', d, Rules(240)).delta, expected)
        self.assertEqual(intervention('neutral_200')('retry', d, Rules(240)).kind, 'correct')
        self.assertEqual(intervention('visible_hold')('retry', d, Rules(240)).kind, 'hold')

    def test_fixed_routes(self):
        a = Decision('A', 1400, 3000, ())
        for kind, mode in [('look', 'high_prop'), ('probe', 'probe_prop')]:
            self.assertEqual(intervention(mode)('retry', a, Rules(240)).kind, kind)

    def test_cross_does_not_use_hidden_state(self):
        a = Decision('A', 1400, 3000, ())
        for mode in ('44', '45', '54', '55'):
            self.assertEqual(intervention(mode)('B4', a, Rules(240)), choose('B4', a, Rules(240)))
        with self.assertRaises(ValueError):
            intervention('visible_hold')('retry', Decision('C', 1560, 2000, ()), Rules(240))

    def test_budget_edge(self):
        # 3875 ms covers the A check but not two downstream 5 ms decisions.
        rules = Rules(240)
        for budget, expected in [(3874, 'look'), (3875, 'probe')]:
            d = Decision('A', 1400, budget-1405, ())
            self.assertEqual(choose('B5', d, rules).kind, expected)
        self.assertEqual(2535 + rules.correction_ms + rules.finish_ms, 3885)

    def test_oracle_upper_bound_and_missing_subsets(self):
        rows = [dict(members=','.join(names), size=k, moment_box_radius_nm=int(k>1),
                     proxy_beta=1.25 if k==3 else 1.)
                for k in (1,2,3) for names in itertools.combinations(('g_-1','g_0','g_1'), k)]
        out = static_gaps(rows[::-1])[0]
        self.assertEqual((out['gap_state'], out['gap_moment']), (.25, .25))
        for bad in (rows[:-1], rows + rows[:1]):
            with self.assertRaises(ValueError):
                static_gaps(bad)

    def test_critical_deadlines_on_triggered_parent(self):
        # The original B04 routes stay frozen. These are timing regressions only.
        import json
        from contact_sim.recovery_world import RecoveryWorld
        from experiments import v60_pilot as p
        from experiments.v60_design import CONFIG, matrix
        from experiments.v60_pilot_review import passed

        cfg = json.loads(CONFIG.read_text())
        spec = next(r for r in matrix(cfg) if r['parent'] == 'S1_000' and
                    r['policy'] == 'B5' and r['revisit_latency_ms'] == 240)
        self.assertEqual(spec['pilot'], 1)
        world = RecoveryWorld(json.loads(p.old.CFG.read_text()), p.make_case(spec), spec['shift_mm'])
        for budget, route in [
                (3874, ('look', '', 'correct')),
                (3875, ('probe', 'direct', '')),
                (3879, ('probe', 'direct', '')),
                (3880, ('probe', 'retreat', 'hold')),
                (3884, ('probe', 'retreat', 'hold')),
                (3885, ('probe', 'retreat', 'correct'))]:
            with self.subTest(budget=budget):
                result, events, raw = p.execute(world, dict(spec, budget_ms=budget),
                                                Rules(240), cfg['max_age_ms'])
                self.assertEqual(tuple(result[k] for k in 'ABC'), route)
                self.assertEqual(passed(raw, result, world.ctl), result['reason'] == 'ok')
                if budget == 3885:
                    self.assertEqual((result['reason'], result['elapsed_ms']), ('ok', budget))
