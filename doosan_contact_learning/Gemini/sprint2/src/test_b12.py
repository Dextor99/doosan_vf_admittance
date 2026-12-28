"""Mocked and analytic tests only. No driver library loaded."""
import unittest
from unittest.mock import Mock, patch
import numpy as np
import b12_run as r


class B12(unittest.TestCase):
    def test_route_and_mid_arc_return(self):
        p = r.PARK
        prev=p
        for offset in r.OFFSETS+[(0,0)]:
            goal=r.posture(p,offset)
            for q in r.nodes(prev,goal,p):
                r.check_arc(q,p)
                self.assertLessEqual(max(abs(q-prev)),7.51)
                self.assertLessEqual(np.count_nonzero(abs(q-prev)>.01),1)
                mid=(prev+q)*.5
                way=list(r.nodes(mid,p,p))
                np.testing.assert_allclose(way[-1],p,atol=1e-9)
                prev=q
            np.testing.assert_allclose(prev,goal,atol=1e-9)

    def test_guard(self):
        for offset in [(2,2),(26,0),(0,-26),(np.nan,0)]:
            with self.assertRaises(r.Hazard):
                list(r.nodes(r.PARK,r.posture(r.PARK,offset),r.PARK))

    def test_nominal_fk(self):
        pos, rot=r.fk(r.PARK)
        self.assertLess(np.linalg.norm(pos-[-6.25,368,425]),1.)
        np.testing.assert_allclose(rot.apply([0,0,1]),[0,0,-1],atol=1e-10)

    def test_fit_split_and_freeze(self):
        theta=np.array([.54,.005,.003,.03,0,0,-5.3,-.03,.05,0])
        blocks=[]
        for offset,train in zip(r.OFFSETS,r.TRAIN):
            q=r.fk(r.posture(r.PARK,offset))[1].as_quat()
            w=r.design(q[None,:],[0,0,0,1])[0]@theta
            if not train:
                w[0]+=.4
            blocks.append(np.column_stack([np.linspace(.016,2.016,126),np.tile(np.r_[w,q],(126,1))]))
        model,*_=r.fit_poses(blocks)
        self.assertAlmostEqual(model['held_out']['rmse'][0],.4)
        self.assertAlmostEqual(model['parameters']['signed_mass'],.54)
        for b in blocks:
            b[:,4]=0
        with self.assertRaisesRegex(ValueError,"Mx"):
            r.fit_poses(blocks)

    def test_no_cli_confirmation(self):
        job=r.Experiment(Mock(),0)
        with patch("builtins.print"), patch("sys.stdin.isatty",return_value=False),self.assertRaises(r.Hazard):
            job.activate(None)
        job.lib.request_control.assert_not_called()

    def test_operator_signal_and_return(self):
        job=r.Experiment(Mock(),0)
        job.active=job.moving=True
        job.lib.stop_safe.return_value=0
        job.lib.arrived.return_value=0
        job.park=r.PARK
        job.interrupt()
        with self.assertRaises(r.Cancel):
            job.cancelled()
        p=np.zeros(25)
        p[:6]=r.PARK
        p[16]=r.STANDBY
        job.watch=Mock(return_value=p)
        job.go=Mock()
        with patch("builtins.print"), patch.object(r,'read',return_value=np.zeros(6)):
            job.finish(False)
        job.lib.stop_safe.assert_called_once_with(0)
        job.go.assert_called_once_with(r.PARK)

    def test_emergency_no_restart(self):
        job=r.Experiment(Mock(),0)
        job.active=job.moving=True
        job.lib.stop_safe.return_value=0
        job.lib.arrived.return_value=0
        job.go=Mock()
        job.finish(True)
        job.go.assert_not_called()
        job.lib.stop_safe.assert_called_once_with(1)
        job.lib.servo_on.assert_not_called()

    def test_real_stream_callback_with_mock_sensor(self):
        job = r.Experiment(Mock(), 0)
        p = np.zeros(25)
        p[:6] = r.PARK
        p[9] = p[16] = p[18] = p[19] = 1
        job.park = r.PARK
        job.pose = Mock(return_value=p)
        ticks = iter(np.arange(0., 10., .016))
        with patch('b1_xjc_win.read', return_value=np.arange(6)*.01), \
             patch('time.perf_counter', side_effect=lambda: next(ticks)), patch('time.sleep'):
            data = job.collect(r.PARK, 2.)
        self.assertEqual(data.shape[1], 11)
        np.testing.assert_allclose(data[0,1:7], np.arange(6)*.01)
        with patch('b1_xjc_win.read', side_effect=TimeoutError):
            with self.assertRaises(r.Hazard):
                job.collect(r.PARK, 2.)

    def test_transfer_sto(self):
        job = r.Experiment(Mock(), 0)
        p = np.zeros(25)
        p[16:19] = [r.OFF, 2, 1]
        job.pose = Mock(return_value=p)
        with self.assertRaises(r.Hazard):
            job.wait(lambda a:a[18], 1., "authority not granted")
        job.lib.movej_safe.assert_not_called()
        job.lib.autonomous.assert_not_called()

    def test_reject_wrong_pose_token(self):
        job = r.Experiment(Mock(), 0)
        with patch("sys.stdin.isatty", return_value=True), patch.object(
                r, "console_response", return_value="POSE 01"), patch("builtins.print"):
            with self.assertRaises(r.Cancel):
                job.confirm('POSE 02', Mock())
        job.lib.movej_safe.assert_not_called()

    def test_all_prompts_precede_actions(self):
        from tempfile import TemporaryDirectory
        job = r.Experiment(Mock(), 0)
        p = np.zeros(25)
        p[:6] = r.PARK
        job.pose = Mock(return_value=p)
        job.check_zero = job.activate = Mock()
        job.lib.record_park.return_value=0
        events = []
        job.approve_target = lambda token, *_: events.append(token)
        job.go = lambda *_: events.append('move')
        def collect(_, duration):
            events.append(duration)
            return np.zeros((10,11))
        job.collect = collect
        model = dict(parameters=dict(signed_mass=.55), mx_range_Nm=.1)
        with TemporaryDirectory() as d, patch.object(r,'preview'), \
             patch.object(r,'fit_poses',return_value=(model,)), patch('builtins.print'):
            job.run(r.Path(d))
        expected = []
        for i in range(1,11):
            expected.extend([f'POSE {i:02}', 'move', 2.])
        self.assertEqual(events, expected+['move'])

    def test_return_starts_at_actual_position(self):
        job = r.Experiment(Mock(), 0)
        job.park = r.PARK
        job.active = True
        p = np.zeros(25)
        p[:6] = r.posture(r.PARK, (0.,-17.))
        p[16] = p[18] = p[19] = 1
        job.pose = Mock(return_value=p)
        job.wrench = Mock(return_value=np.zeros(6))
        def step(target):
            self.assertLessEqual(max(abs(p[:6]-target)),7.51)
            p[:6] = target
        job.step = step
        job.interrupt(r.signal.SIGTERM, None)
        with patch('builtins.print'):
            job.finish(False)
        np.testing.assert_allclose(p[:6], r.PARK)

    def test_separate_hover_export_guards(self):
        import b12_export as export
        from tempfile import TemporaryDirectory
        theta = np.array([.54,.005,.003,.03,0,0,-5.3,-.03,.05,0])
        def synthetic(joints, seconds):
            q = r.fk(joints)[1].as_quat()
            w = r.design(q[None,:],[0,0,0,1])[0]@theta
            t = np.linspace(.016, seconds+.016, int(seconds*62)+1)
            return np.column_stack([t,np.tile(np.r_[w,q],(len(t),1))])

        with TemporaryDirectory() as temp:
            d = r.Path(temp)
            p = np.zeros(25)
            p[:6] = r.PARK
            p[12] = 425.
            p[16:20] = [r.STANDBY,12,1,1]
            np.save(d/'park.npy',p)
            np.save(d/'monitor.npy', np.array([np.r_[1,p],np.r_[2,p]]))
            for i,ofs in enumerate(r.OFFSETS):
                np.save(d/f'pose{i}.npy',synthetic(r.posture(r.PARK,ofs),2.))
            b = synthetic(r.PARK,60.)
            np.save(d/'noise.npy',b)
            p[12] = 350.
            p[17:20] = [4,0,0]
            hover = np.column_stack([b[:,0],np.tile(p,(len(b),1))])
            hover[:,7:11] = b[:,7:11]
            np.save(d/'hover_monitor.npy',hover)
            np.save(d/'height_mm.npy',425.)
            with self.assertRaisesRegex(ValueError,'work-height'):
                export.load_run(d)
            np.save(d/'height_mm.npy',350.)
            (d/'poses_complete').touch()
            with patch('builtins.print'):
                export.export(d)
            import json
            windows=json.loads((d/'review'/'b1_noise_bounds.json').read_bytes())["windows"]
            self.assertEqual(set(windows),{"1","10","25","50"})
            for w in windows.values():
                self.assertEqual(set(w["rho_mm"]),{"0.5","2.0","3.5","5.0"})
            hover[200,17] = r.OFF
            np.save(d/'hover_monitor.npy',hover)
            with self.assertRaisesRegex(ValueError,'work-height'):
                export.load_run(d)

    def test_sto_never_requests_or_enables(self):
        job = r.Experiment(Mock(), None, allow_servo=True)
        p = r.offline_pose()
        with patch("sys.stdin.isatty",return_value=True), self.assertRaises(r.Hazard):
            job.activate(p)
        job.lib.request_control.assert_not_called()
        job.lib.servo_on.assert_not_called()

    def test_transfer_diagnostic_rejects_motion_or_stop(self):
        job = r.Experiment(Mock(), None)
        job.park = r.PARK
        job.check_zero = Mock()
        for index, value in [(16,r.MOVING),(16,5),(17,3),(21,.3),(5,.1)]:
            start = r.offline_pose()
            start[16:18] = [r.STANDBY,4]
            changed = start.copy()
            changed[index] = value
            job.pose = Mock(return_value=changed)
            with patch("sys.stdin.isatty",return_value=True), self.assertRaises(r.Hazard):
                job.activate(start)
        job.lib.request_control.assert_not_called()

    def test_off_requires_distinct_enable_and_auto(self):
        job = r.Experiment(Mock(),0,allow_servo=True)
        job.park = r.PARK
        p = np.zeros(25)
        p[:6] = r.PARK
        p[16:19] = [r.OFF,4,0]
        job.pose = lambda:p.copy()
        job.check_zero = Mock()
        def transfer():
            p[18] = 1
            return 0
        def enable():
            p[16:18] = [r.STANDBY,4]
            return 0
        job.lib.request_control.side_effect = transfer
        job.lib.servo_on.side_effect = enable
        job.lib.confirm_standby.return_value = 0
        prompts = []
        def confirm(token, verify, *args):
            verify()
            prompts.append(token)
            if token=="B12 AUTO":
                raise r.Cancel()
        job.confirm = confirm
        with patch("sys.stdin.isatty",return_value=True), patch("builtins.print"), self.assertRaises(r.Cancel):
            job.activate(p.copy())
        self.assertEqual(prompts,["B12 TRANSFER","SERVO ONCE","B12 AUTO"])
        job.lib.servo_on.assert_called_once()
        job.lib.autonomous.assert_not_called()
        job.lib.movej_safe.assert_not_called()

    def test_off_rechecks_grant_after_confirmation(self):
        job = r.Experiment(Mock(),0,allow_servo=True)
        job.park = r.PARK
        p = np.zeros(25)
        p[:6] = r.PARK
        p[16:19] = [r.OFF,4,1]
        job.pose = lambda:p.copy()
        job.check_zero = Mock()
        job.lib.request_control.return_value = 0
        def confirm(token, verify, *args):
            verify()
            if token=="SERVO ONCE":
                p[18]=0
        job.confirm = confirm
        with patch("builtins.print"), self.assertRaises(r.Hazard):
            job.off_setup()
        job.lib.servo_on.assert_not_called()

    def test_record_rejected_monitor_frame_no_restart(self):
        job = r.Experiment(Mock(),0)
        job.park = r.PARK
        p = np.zeros(25)
        p[:6] = r.posture(r.PARK, (13.,0.))
        p[16:21] = [r.STANDBY,11,1,0,97]
        job.pose = Mock(return_value=p)
        with self.assertRaisesRegex(r.Hazard, 'safety=11 grant=1 run=0 seq=97'):
            job.watch(np.zeros(6))
        np.testing.assert_equal(job.trace[-1][1:], p)
        job.lib.movej_safe.assert_not_called()
        job.lib.prepare_run.assert_not_called()
