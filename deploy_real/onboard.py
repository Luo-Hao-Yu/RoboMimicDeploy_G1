"""G1 onboard standby, remote input checks and asynchronous speech."""
from __future__ import annotations

from contextlib import contextmanager
import fcntl
import math
from pathlib import Path
import threading
import time

from .control import A, F1, F2, SELECT, START, Phase

IDLE = '当前待命，长按右侧功能键唤醒'
WAITING = '检查通过，等待按启动键接管'
STOPPING = '正在退出控制，注意支撑'
RADIO_TIMEOUT = 0.35


@contextmanager
def exclusive_session(root, name='parkour'):
    folder = Path(root) / 'logs'
    folder.mkdir(exist_ok=True)
    with (folder / (name + '.lock')).open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError('Parkour session already active') from None
        yield


def fault_text(error):
    text = str(error).lower()
    for words, message in (
        (('joint position outside',), '关节角度越界'),
        (('tracking',), '关节跟踪保护'),
        (('posture not ready',), '关节姿态未就绪'),
        (('wireless',), '遥控数据超时'),
        (('start confirmation',), '等待启动超时'),
        (('remote stop',), '收到退出请求'),
        (('shutdown failed',), '退出异常，请确认支撑'),
        (('depth', 'camera', 'realsense', 'device connected'), '深度相机异常'),
        (('motionswitcher',), '控制权切换失败'),
        (('lowstate', 'lowcmd', 'stale action state'), '机器人通信异常'),
        (('already active',), '已有程序在运行'),
        (('temperature', 'motor fault'), '电机状态异常'),
        (('tilt',), '机身倾斜异常'),
        (('inference', 'policy', 'action'), '策略推理异常'),
    ):
        if any(word in text for word in words):
            return message
    return '控制异常，请检查日志'


class Speaker:
    """Only the speech thread calls the SDK. Drop superseded announcements."""
    def __init__(self):
        self.condition = threading.Condition()
        self.pending = None
        self.stopped = False
        self.thread = threading.Thread(target=self._run, name='parkour-voice', daemon=True)
        self.thread.start()

    def say(self, text, urgent=False):
        with self.condition:
            if not self.pending or urgent or not self.pending[1]:
                self.pending = (text, urgent)
                self.condition.notify()

    def _run(self):
        client = None
        next_speech = 0.
        while True:
            with self.condition:
                while not self.pending and not self.stopped:
                    self.condition.wait()
                if self.stopped and not self.pending:
                    return
                delay = next_speech - time.monotonic()
                if delay > 0 and not self.pending[1]:
                    self.condition.wait(delay)
                    continue
                text, _ = self.pending
                self.pending = None
            try:
                if client is None:
                    from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient
                    client = AudioClient()
                    client.SetTimeout(1.)
                    client.Init()
                code = client.TtsMaker(text, 0)
                print(f'Voice code={code} {text}', flush=True)
                next_speech = time.monotonic() + min(2.5, .18 * len(text))
            except Exception as exc:
                print(f'Voice unavailable: {exc}', flush=True)

    def close(self):
        with self.condition:
            self.stopped = True
            self.condition.notify()
        self.thread.join(timeout=2.5)


class Remote:
    """Only a continuous, centered F2 hold followed by release can wake PC2."""
    def __init__(self, speaker, deadzone):
        self.speaker = speaker
        self.deadzone = deadzone
        self.last_packet = None
        self.stop = threading.Event()
        self.standby()

    def standby(self, status=IDLE):
        self.status = status
        self.hold = None
        self.previous = None
        # An idle handset may not transmit until the first button press.
        self.can_press = not self.last_packet or self.last_packet[1] == 0
        self.motion_confirmed_at = None

    def receive(self, packet):
        if packet.keys & (SELECT | F1):
            self.stop.set()
        axes = (packet.lx, packet.ly, packet.rx, packet.ry)
        if all(math.isfinite(x) and abs(x) <= 1.1 for x in axes):
            self.last_packet = (time.monotonic(), int(packet.keys), max(map(abs, axes)),
                                max(abs(packet.ly), abs(packet.rx)))
        else:
            self.last_packet = None
            self.stop.set()

    def poll_wake(self, now):
        packet = self.last_packet
        if self.hold is not None and (not packet or now - self.previous > RADIO_TIMEOUT):
            self.can_press = False
            self.hold = None
        if not packet or now - packet[0] > RADIO_TIMEOUT:
            return False
        stamp, keys, stick, _ = packet
        self.previous = stamp
        if stick > self.deadzone or keys not in (0, F2):
            self.hold = None
            self.can_press = False
        elif keys == F2:
            if self.can_press and self.hold is None:
                self.stop.clear()
                self.hold = stamp
        else:
            self.can_press = True
            if self.hold is not None:
                duration = stamp - self.hold
                self.hold = None
                if 2. <= duration <= 8. and not self.stop.is_set():
                    self.can_press = False
                    return True
                self.speaker.say(self.status)
        return False

    def say(self, status, urgent=False):
        if self.status != status:
            self.status = status
            self.speaker.say(status, urgent)

    def controls(self, phase, state, steps, elapsed, now):
        if phase == Phase.WAITING:
            if elapsed > 60:
                raise TimeoutError('Start confirmation timed out')
            if steps < 50 or elapsed < 1:
                self.can_press = False
                return 0
            self.say(WAITING)
            key = START
        elif phase == Phase.READY:
            key = A
        else:
            self.can_press = False
            if phase == Phase.POLICY:
                self.check_motion(state, now)
            return 0
        # Allow the two DDS topics to arrive in either order. Require a
        # neutral LowState in the new phase before accepting another key.
        packet = self.last_packet
        if not state.buttons:
            self.can_press = not packet or packet[1] == 0
        elif state.buttons != key:
            self.can_press = False
        elif (self.can_press and packet and 0 <= now - packet[0] <= RADIO_TIMEOUT
              and packet[1] == key and packet[2] <= self.deadzone):
            self.can_press = False
            return key
        return 0

    def check_motion(self, state, now):
        # rt/wirelesscontroller falls silent at rest even with a live radio.
        # A frozen nonzero stick in LowState must not sustain locomotion.
        if max(abs(state.sticks[1]), abs(state.sticks[2])) <= self.deadzone:
            self.motion_confirmed_at = None
            return
        # The neutral packet may arrive slightly before the matching LowState.
        if self.motion_confirmed_at is None:
            self.motion_confirmed_at = now
        p = self.last_packet
        if p and p[3] > self.deadzone:
            self.motion_confirmed_at = max(self.motion_confirmed_at, p[0])
        if now - self.motion_confirmed_at > RADIO_TIMEOUT:
            raise TimeoutError('Wireless remote timeout during motion')

    def motion_fresh(self, now):
        p = self.last_packet
        return bool(p and 0 <= now - p[0] <= RADIO_TIMEOUT and p[3] > self.deadzone)

    def announce_output(self, controller, action):
        phase = controller.phase
        if phase == Phase.RAMP:
            self.say('已接管电机，正在调整姿态')
        elif phase == Phase.SETTLING:
            self.say('正在检查关节姿态')
        elif phase == Phase.READY:
            self.say('关节姿态就绪')
        elif phase == Phase.POLICY and controller.tracking_guard.active:
            self.say('关节跟踪保护中', urgent=True)
        elif phase == Phase.POLICY and action is not None and action.generation == controller.generation:
            if action.command[0] > 0:
                self.say('策略控制，前进指令')
            elif action.command[2] != 0:
                self.say('策略控制，转向指令')
            elif self.status in ('策略控制，前进指令', '策略控制，转向指令'):
                self.say('策略控制，速度指令已归零')
            elif self.status != '策略控制，速度指令已归零':
                self.say('策略控制，当前零速指令')


def serve(cfg, session):
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
    from unitree_sdk2py.idl.unitree_go.msg.dds_ import WirelessController_
    ChannelFactoryInitialize(cfg['domain_id'], cfg['network'])
    speaker = Speaker()
    remote = Remote(speaker, cfg['control']['joystick_deadzone'])
    subscriber = ChannelSubscriber('rt/wirelesscontroller', WirelessController_)
    subscriber.Init(remote.receive, 10)
    try:
        print('STANDBY: wireless input only. Hold F2 for 2 s and release.', flush=True)
        while True:
            time.sleep(.02)
            if not remote.poll_wake(time.monotonic()):
                continue
            try:
                remote.say('已唤醒，正在检查')
                session(remote)
                remote.standby()
                speaker.say('已返回待命')
            except Exception as exc:
                print(f'Session failed: {exc}', flush=True)
                status = fault_text(exc)
                remote.say(status, urgent=True)
                remote.standby(status + '，已返回待命')
            print('STANDBY: new F2 hold required.', flush=True)
    finally:
        subscriber.Close()
        speaker.close()
