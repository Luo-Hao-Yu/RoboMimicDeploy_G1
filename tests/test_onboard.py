"""Onboard tests with synthetic radio packets and no physical I/O."""
import os
from pathlib import Path
import tempfile
import threading
import time
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

import numpy as np

from deploy_real.control import A, F1, F2, SELECT, START, Phase, ActionSample
from deploy_real.onboard import IDLE, WAITING, Remote, Speaker, exclusive_session, fault_text, serve

os.environ.setdefault('CYCLONEDDS_HOME',str(Path(__file__).resolve().parents[1]/'.deps/cyclonedds'))


def packet(keys=0, ly=0.):
    return SimpleNamespace(keys=keys, lx=0., ly=ly, rx=0., ry=0.)


class RemoteTests(TestCase):
    def setUp(self):
        self.voice = Mock()
        self.remote = Remote(self.voice, .12)

    def receive(self, now, keys, ly=0.):
        with patch('deploy_real.onboard.time.monotonic', return_value=now):
            self.remote.receive(packet(keys, ly))

    def radio(self, now, keys, ly=0.):
        self.receive(now, keys, ly)
        return self.remote.poll_wake(now)

    def test_first_short_press_queries_then_hold_needs_release(self):
        self.assertFalse(self.radio(0, F2))
        self.assertFalse(self.radio(.1, 0))
        self.voice.say.assert_called_once_with(IDLE)
        for i in range(60):
            self.assertFalse(self.radio(10 + i*.05, F2))
        self.assertTrue(self.radio(13, 0))
        self.assertFalse(self.radio(13.05, 0))

    def test_mixed_off_center_stale_and_stuck_holds_do_not_wake(self):
        for keys, ly in ((START, 0), (F2 | A, 0), (F1, 0), (SELECT, 0), (F2, .5)):
            self.radio(0, F2)
            self.radio(.1, keys, ly)
            for i in range(2, 30):
                self.radio(i*.1, F2)
            self.assertFalse(self.radio(3, 0))
        self.radio(4, F2)
        for i in range(30):
            self.radio(5+i*.1, F2)
        self.assertFalse(self.radio(8, 0))
        for i in range(90):
            self.radio(10+i*.1, F2)
        self.assertFalse(self.radio(19, 0))

    def test_warmup_neutral_and_independent_key_confirmation(self):
        state = SimpleNamespace(buttons=START)
        def read(phase, steps=60):
            return self.remote.controls(phase, state, steps, 1.2, 1.2)
        self.receive(1., START)
        self.assertFalse(read(Phase.WAITING, 49))
        self.assertFalse(read(Phase.WAITING))
        state.buttons = 0
        self.receive(1.05, 0)
        self.assertFalse(read(Phase.WAITING))
        state.buttons = START
        self.receive(1.1, START)
        self.assertEqual(read(Phase.WAITING), START)
        self.assertFalse(read(Phase.WAITING))
        state.buttons = A
        self.assertFalse(read(Phase.SETTLING))
        self.assertFalse(read(Phase.READY))
        state.buttons = 0
        self.receive(1.15, 0)
        self.assertFalse(read(Phase.READY))
        state.buttons = A
        self.assertFalse(read(Phase.READY))
        self.receive(1.2, A)
        self.assertEqual(read(Phase.READY), A)
        with self.assertRaises(TimeoutError):
            self.remote.controls(Phase.WAITING, state, 3000, 61., 61.)

    def test_idle_silence_is_normal_frozen_motion_is_not(self):
        state = SimpleNamespace(sticks=[0., 0., 0., 0.])
        self.remote.check_motion(state, 1.)
        self.remote.check_motion(state, 20.)
        self.receive(21., 0, .4)
        state.sticks[1] = .4
        self.remote.check_motion(state, 21.)
        self.assertTrue(self.remote.motion_fresh(21.1))
        self.receive(21.3, 0, .4)
        self.remote.check_motion(state, 21.3)
        self.receive(21.4, 0)
        self.remote.check_motion(state, 21.4)
        self.assertFalse(self.remote.motion_fresh(21.4))
        with self.assertRaisesRegex(TimeoutError, 'Wireless'):
            self.remote.check_motion(state, 21.7)
        self.remote.receive(packet(SELECT))
        self.remote.receive(packet())
        self.assertTrue(self.remote.stop.is_set())

    def test_policy_voice_waits_for_current_output_and_deduplicates(self):
        controller = SimpleNamespace(phase=Phase.POLICY, generation=1,
                                     tracking_guard=SimpleNamespace(active=False))
        action = SimpleNamespace(command=[.2, 0., 0.], generation=0)
        self.remote.announce_output(controller, action)
        self.voice.say.assert_not_called()
        action.generation = 1
        for forward in (.2, .2, 0., 0.):
            action.command[0] = forward
            self.remote.announce_output(controller, action)
        self.assertEqual(self.voice.say.call_count, 2)
        self.assertIn('归零', self.remote.status)
        self.assertIn('越界', fault_text('Measured joint position outside limits'))

    def test_standby_lock_is_separate_from_motor_session(self):
        with tempfile.TemporaryDirectory() as root, exclusive_session(root, 'standby'):
            with exclusive_session(root), self.assertRaisesRegex(RuntimeError, 'already active'):
                with exclusive_session(root):
                    self.fail('second motor session')
            with exclusive_session(root):
                pass

    def test_passive_standby_and_fault_need_a_new_wake(self):
        cfg = dict(domain_id=0, network='lo', control=dict(joystick_deadzone=.12))
        session = Mock(side_effect=RuntimeError('LowState timeout'))
        keys = iter([START, 0, A, 0] + [F2]*60 + [0, START, 0, F2, 0])
        with patch('unitree_sdk2py.core.channel.ChannelFactoryInitialize'), \
             patch('unitree_sdk2py.core.channel.ChannelSubscriber') as sub, \
             patch('unitree_sdk2py.core.channel.ChannelPublisher') as pub, \
             patch('deploy_real.onboard.Speaker', return_value=self.voice), \
             patch('deploy_real.onboard.time') as clock:
            clock.monotonic.return_value = 0.
            def tick(_):
                clock.monotonic.return_value += .05
                sub.return_value.Init.call_args[0][0](packet(next(keys)))
            clock.sleep.side_effect = tick
            with self.assertRaises(StopIteration):
                serve(cfg, session)
            pub.assert_not_called()
            session.assert_called_once()
            sub.return_value.Close.assert_called_once()
            self.assertIn('通信异常，已返回待命', self.voice.say.call_args[0][0])

    def test_urgent_voice_replaces_stale_pending_speech(self):
        busy, resume = threading.Event(), threading.Event()
        def speak(text, speaker_id):
            busy.set()
            resume.wait(2)
            return 0
        with patch('unitree_sdk2py.g1.audio.g1_audio_client.AudioClient') as audio:
            tts = audio.return_value.TtsMaker
            tts.side_effect = speak
            speaker = Speaker()
            try:
                speaker.say('测试')
                self.assertTrue(busy.wait(1))
                speaker.say('前进')
                speaker.say('故障', urgent=True)
                speaker.say('旧状态')
            finally:
                resume.set()
                speaker.close()
            self.assertEqual([call[0][0] for call in tts.call_args_list], ['测试', '故障'])

    def test_session_from_checks_to_select_with_mock_motors(self):
        from deploy_real.deploy_real import run
        from deploy_real.parkour_policy import ParkourPolicy
        from deploy_real.real_config import load_config
        from deploy_real.robot_state import RobotState
        cfg = load_config()
        cfg['control'].update(ramp_s=.02, ready_hold_s=.02, damping_duration_s=.02)
        policy = ParkourPolicy(cfg['policy_config'])
        transport, camera, worker = Mock(), Mock(), Mock()
        transport.lock = threading.Lock()
        camera.read.side_effect = lambda: (time.monotonic_ns(), np.ones((36,64),np.float32))
        worker.statistics.return_value = {}
        def action():
            now = time.monotonic_ns()
            generation = worker.request.call_args[0][0]
            return ActionSample(policy.default_q, np.zeros(23), now, now, now, generation,
                                command=np.zeros(3)), 60
        worker.snapshot.side_effect = action
        last = None
        def snapshot():
            nonlocal last
            status = self.remote.status
            keys = 0
            if status == WAITING:
                transport.send.assert_not_called()
                keys = START
            elif status == '关节姿态就绪' and last == status:
                keys = A
            elif '零速' in status:
                keys = SELECT
            last = status
            self.remote.receive(packet(keys))
            transport.latest = RobotState(policy.default_q, np.zeros(23), np.array([1.,0,0,0]),
                np.zeros(3), np.zeros(23), np.zeros(23,dtype=np.uint32), keys, np.zeros(4),
                4, 100, time.monotonic_ns())
            return transport.latest
        transport.snapshot.side_effect = snapshot
        with tempfile.TemporaryDirectory() as directory, \
             patch('deploy_real.deploy_real.ROOT', Path(directory)), \
             patch('deploy_real.unitree_transport.UnitreeTransport', return_value=transport), \
             patch('deploy_real.deploy_real.create_depth_source', return_value=camera), \
             patch('deploy_real.deploy_real.InferenceWorker', return_value=worker):
            run(cfg, policy, True, 2., remote=self.remote)
        transport.release_control.assert_called_once_with(cancel=self.remote.stop)
        self.assertTrue(self.remote.stop.is_set())
        self.assertTrue(transport.send_damping.called)
        transport.close.assert_called_once()
        camera.close.assert_called_once()
