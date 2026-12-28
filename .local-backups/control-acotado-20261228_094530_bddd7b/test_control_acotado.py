"""Pruebas sin conexión DDS, sin robot y sin reproducción de audio."""
import copy
import json
import multiprocessing as mp
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

from control_core import *
import lanzador_control as launcher


def hung_worker():
    os.setsid()
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    while True:
        time.sleep(0.05)


class ControlTests(unittest.TestCase):
    def setup_session(self, case="P32", **kwargs):
        self.calls, self.events = [], []
        self.session = Session(make_plan(case, **kwargs), demo_profile(),
                               lambda *args: self.calls.append(args),
                               lambda kind, **fields: self.events.append((kind, fields)))
        self.now = 0.0
        return self.session

    def tick(self, mode=2, operator=None, sample=None):
        self.now += PERIOD
        self.session.ingest(sample if sample is not None else demo_sample(mode), self.now)
        self.session.tick(self.now, operator)

    def arm(self):
        for _ in range(35):
            self.tick()
        self.assertEqual(self.session.phase, "ready")
        self.assertEqual(self.calls, [])
        self.tick(operator="arm")

    def test_no_commands_before_arm(self):
        self.setup_session()
        for _ in range(100):
            self.tick()
        self.assertEqual(self.calls, [])

    def test_no_data_does_not_publish(self):
        s = self.setup_session()
        for i in range(502):
            s.tick(i * PERIOD, "arm")
        self.assertTrue(s.fault)
        self.assertFalse(self.calls)

    def test_one_sample_cannot_arm(self):
        s = self.setup_session()
        s.ingest(demo_sample(), 0)
        for i in range(24):
            s.tick(i * PERIOD, "arm")
        self.assertFalse(self.calls)

    def test_gesture_once_requires_manual_finish(self):
        s = self.setup_session()
        self.arm()
        for _ in range(70):
            self.tick(8)
        self.assertFalse(s.done)
        self.assertTrue(s.confirm_requested)
        self.assertEqual(sum(c[3] == "SWING" for c in self.calls), 1)
        self.tick(8, "finish:1")
        self.assertTrue(s.done)

    def test_not_seeing_action_mode_blocks_finish(self):
        s = self.setup_session()
        self.arm()
        for _ in range(70):
            self.tick(2, "finish:1")
        self.assertFalse(s.done)
        self.assertFalse(s.confirm_requested)

    def test_action_timeout_aborts(self):
        s = self.setup_session()
        self.arm()
        for _ in range(1300):
            self.tick(2)
        self.assertEqual(s.fault, "fin_de_accion_no_confirmado")

    def test_p33_preserves_index_and_no_saving(self):
        s = self.setup_session("P33", index=37)
        s.profile["observed_actions"]["PLAYTEACH:37"] = {"seconds": .8}
        self.arm()
        for _ in range(70):
            self.tick(23)
        self.tick(23, "finish:1")
        self.assertTrue(s.done)
        self.assertEqual([c[4] for c in self.calls if c[3] == "PLAYTEACH"], [37])
        self.assertEqual({c[3] for c in self.calls}, {"PLAYTEACH", "DEFAULT"})

    def test_p34_second_requires_first_confirmation_and_audio(self):
        s = self.setup_session("P34")
        audio = ["running"]
        s.audio_poll = lambda: audio[0]
        self.arm()
        for _ in range(80):
            self.tick(8, "finish:1")
        self.assertEqual(s.stage, 0)
        audio[0] = "done"
        self.tick(8)
        self.assertTrue(s.confirm_requested)
        self.assertFalse(any(c[3] == "SHAKE" for c in self.calls))
        self.tick(8, "finish:1")
        self.tick(2)
        for _ in range(70):
            self.tick(9)
        self.tick(9, "finish:2")
        self.assertTrue(s.done)
        self.assertEqual([c[3] for c in self.calls if c[3] != "DEFAULT"], ["SWING", "SHAKE"])

    def test_audio_error_aborts(self):
        s = self.setup_session("P34")
        self.arm()
        s.audio_poll = lambda: "error"
        self.tick(8)
        self.assertEqual(s.fault, "audio_local_fallo")

    def test_walk_pulse_returns_zero(self):
        s = self.setup_session("P35", x=.02, seconds=.1)
        self.arm()
        for _ in range(80):
            self.tick()
        positive = [c for c in self.calls if c[0]]
        self.assertGreater(len(positive), 0)
        self.assertLessEqual(len(positive), 6)
        self.assertTrue(all(c == (0., 0., 0., "DEFAULT", 0) for c in self.calls[len(positive):]))
        self.assertEqual({c[3] for c in self.calls}, {"DEFAULT"})
        self.tick(operator="finish:1")
        self.assertTrue(s.done)

    def test_walk_rejects_limits(self):
        for args in ({}, {"x":.06}, {"x":.01,"yaw":.01}, {"x":float("nan")},
                     {"x":.01,"seconds":.6}, {"x":True}):
            with self.subTest(args=args), self.assertRaises(ValueError):
                make_plan("P35", **args)

    def test_yaw_only_allowed(self):
        self.assertEqual(make_plan("P35", yaw=-.02)["x"], 0)

    def test_invalid_teaching_index(self):
        for index in (None, 0, -1, True, 65536, 1.5):
            with self.subTest(index=index), self.assertRaises(ValueError):
                make_plan("P33", index=index)

    def test_forbidden_gesture_and_nonwalk_axis(self):
        for kwargs in ({"gesture":"START"}, {"x":.01}, {"index":1}):
            with self.assertRaises(ValueError):
                make_plan("P32", **kwargs)

    def test_p36_never_publishes_even_with_operator_input(self):
        s = self.setup_session("P36")
        for _ in range(100):
            self.tick(operator="arm")
        self.assertFalse(self.calls)
        self.assertEqual(s.phase, "observing")

    def test_stale_aborts_without_repeating_gesture(self):
        s = self.setup_session()
        self.arm()
        self.now += .1
        s.tick(self.now)
        for _ in range(6):
            self.now += .1
            s.tick(self.now)
        self.assertEqual(s.fault, "telemetria_ausente_u_obsoleta")
        self.assertEqual(sum(c[3] == "SWING" for c in self.calls), 1)

    def test_blocked_loop_aborts_before_new_command(self):
        s = self.setup_session("P35", x=.02)
        self.arm()
        count = len(self.calls)
        self.now += .25
        s.ingest(demo_sample(), self.now)
        s.tick(self.now)
        self.assertEqual(s.fault, "bucle_de_control_retrasado")
        self.assertEqual(len(self.calls), count)

    def test_cancel_no_resume(self):
        s = self.setup_session()
        self.arm()
        self.tick(operator="cancel")
        count = len(self.calls)
        for _ in range(50):
            self.tick(8, "arm")
        self.assertEqual(len(self.calls), count)
        self.assertEqual(s.fault, "cancelado_por_operador")

    def test_alarm_motor_remote_and_disabled_modes(self):
        mutations = [lambda d:d.update(battery_alarm=1),
                     lambda d:d["motors"][0].update(error=1),
                     lambda d:d["axes"].__setitem__(0,.1),
                     lambda d:d["buttons"].__setitem__(0,1),
                     lambda d:d.update(mode=30), lambda d:d.update(mode=26),
                     lambda d:d.update(mode=1)]
        for mutate in mutations:
            s = self.setup_session()
            sample = demo_sample()
            mutate(sample)
            self.tick(sample=sample, operator="arm")
            self.assertTrue(s.fault)
            self.assertFalse(self.calls)

    def test_nonstationary_does_not_arm(self):
        s = self.setup_session()
        for _ in range(100):
            sample = demo_sample()
            sample["motors"][0]["vel"] = .2
            self.tick(sample=sample, operator="arm")
        self.assertEqual(s.phase, "preflight")
        self.assertFalse(self.calls)

    def test_schema_nan_and_bad_orientation(self):
        for mutate in (lambda d:d["motors"].pop(),
                       lambda d:d["motors"][0].update(vel=float("nan")),
                       lambda d:d.update(orientation=[0,0,0,0]),
                       lambda d:d["motors"][0].update(id=1)):
            sample = demo_sample()
            mutate(sample)
            with self.assertRaises(ValueError):
                validate_sample(sample)

    def test_profile_intentionally_incomplete(self):
        profile = json.loads((Path(__file__).parent / "perfil_robot.json").read_text())
        with self.assertRaises(ValueError):
            validate_profile(profile, make_plan("P32"))

    def test_profile_walk_caps_and_evidence(self):
        p = demo_profile()
        validate_profile(p, make_plan("P35", x=.02))
        p["walk_command_cap"] = .01
        with self.assertRaises(ValueError):
            validate_profile(p, make_plan("P35", x=.02))
        p = demo_profile()
        p["baseline_evidence"] = ""
        with self.assertRaises(ValueError):
            validate_profile(p, make_plan("P32"))

    def test_snapshot_detaches_native_arrays(self):
        native = NS(workmode=2, motor_data=[NS(motor_id=i,pos=0,vel=0,tau=0,error=0,temperature=25) for i in range(21)],
                    imu_data=NS(angular_vel=[0]*3,ori=[1,0,0,0]),
                    remote_data=NS(axes=[0]*2,button=[0]*14),
                    bms_data=NS(battery_alarm=0,battery_soc=80))
        buffer = launcher.SampleBuffer()
        buffer.callback(native)
        native.motor_data[0].vel = 99
        native.imu_data.ori[0] = 99
        value = buffer.read()[0]
        self.assertEqual(value["motors"][0]["vel"], 0)
        self.assertEqual(value["orientation"][0], 1)
        buffer.callback(NS())
        buffer.callback(native)
        self.assertIsNotNone(buffer.read()[3])

    def test_demo_all_five_without_sdk_import(self):
        import builtins
        original_import = builtins.__import__
        def guarded(name, *args, **kwargs):
            if name == "highcontrol_py":
                raise AssertionError("DEMO intentó importar SDK")
            return original_import(name, *args, **kwargs)
        with tempfile.TemporaryDirectory() as directory, patch("builtins.__import__", guarded):
            for case, kwargs in (("P32",{}),("P33",{"index":1}),("P34",{}),
                                 ("P35",{"x":.02}),("P36",{})):
                with self.subTest(case=case):
                    plan = make_plan(case, **kwargs)
                    report = launcher.Report(Path(directory), "SIMULADO", plan)
                    self.assertEqual(launcher.run_demo(plan, report), 0)
                    data = json.loads((report.path / "informe.json").read_text())
                    self.assertEqual(data["result"], "SIMULADO")
                    self.assertFalse(data["physical_stop_confirmed"])
                    events = [json.loads(line) for line in (report.path / "eventos.jsonl").read_text().splitlines()]
                    actions = [e["command"] for e in events if e["kind"] == "publish_attempt"]
                    self.assertTrue(set(actions) <= {"DEFAULT", "SWING", "SHAKE", "PLAYTEACH"})
                    if case == "P36":
                        self.assertFalse(actions)

    @unittest.skipUnless(sys.platform == "linux", "Bloqueo POSIX")
    def test_publisher_lock_excludes_and_releases(self):
        with launcher.PublisherLock():
            with self.assertRaises(RuntimeError):
                with launcher.PublisherLock():
                    pass
        with launcher.PublisherLock():
            pass

    @unittest.skipUnless(sys.platform == "linux", "Supervisor POSIX")
    def test_supervisor_terminates_hung_process(self):
        process = mp.get_context("spawn").Process(target=hung_worker)
        process.start()
        time.sleep(.2)
        events = []
        started = time.monotonic()
        self.assertTrue(launcher.terminate_worker(process, lambda kind, **kw:events.append(kind)))
        self.assertLess(time.monotonic() - started, 3)
        self.assertIn("worker_forced_kill", events)
        self.assertFalse(process.is_alive())

    def test_default_mode_is_demo(self):
        self.assertFalse(launcher.parse_args([]).robot)


if __name__ == "__main__":
    unittest.main(verbosity=2)
