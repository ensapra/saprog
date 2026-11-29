"""Real MuJoCo dynamics and Qt routing; optional simulation dependencies required."""

import importlib.util
import json
import os
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from unittest.mock import patch

import numpy as np

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from PySide6.QtCore import QEvent, QPoint, QPointF, Qt  # noqa: E402
from PySide6.QtGui import QWheelEvent  # noqa: E402
from PySide6.QtTest import QTest  # noqa: E402
from PySide6.QtWidgets import QApplication  # noqa: E402
from ros_manager import RosDataManager  # noqa: E402
from simulation.engine import Simulation  # noqa: E402
from simulation.model import (  # noqa: E402
    LEGS,
    ROOT,
    SERVOS,
    URDF,
    bounds_profile,
    configuration_signature,
)
from simulation.policy import (  # noqa: E402
    ACTION_SCALE,
    PERIOD,
    POLICY_SPEED,
    Policy,
    action_targets,
    advance_gait_phase,
    gait_frequency,
    observation,
)
from simulation.policy_runner import PolicyRunner  # noqa: E402
from simulation.runtime import attach_simulation  # noqa: E402
from tabs.controller.leg_lift import AllLegModel  # noqa: E402
from tabs.controller.playback import ControllerPlayback  # noqa: E402

APP = QApplication.instance() or QApplication([])
HAS_MUJOCO = importlib.util.find_spec("mujoco") is not None


def policy_document(sim):
    return {"schema_version": 2, "servos": list(SERVOS), "signature": configuration_signature(),
            "period": PERIOD, "action_scale": ACTION_SCALE, "speed": POLICY_SPEED,
            "nominal": sim.initial.tolist(), "bounds": sim.bounds.tolist(),
            "layers": [{"weight": np.zeros((b, a)).tolist(), "bias": np.zeros(b).tolist()}
                       for a, b in zip((41, 64, 64), (64, 64, 12))]}


@unittest.skipUnless(HAS_MUJOCO, "Install desktop/requirements.txt")
class PhysicsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.sim = Simulation(supported=True)

    def setUp(self):
        self.sim.reset()

    def test_reported_mass_distribution_and_single_leg_consistency(self):
        source = ET.parse(URDF).getroot()
        legs = ("front_right", "back_right", "front_left", "back_left")
        model = self.sim.model
        self.assertAlmostEqual(float(model.body_mass.sum()), 1.473, places=12)
        self.assertAlmostEqual(float(model.body("base").mass[0]), 1.033, places=12)
        for leg in legs:
            links = [link for link in source.findall("link")
                     if link.get("name").startswith(leg + "_")]
            self.assertEqual(len(links), 4)
            self.assertAlmostEqual(sum(float(model.body(link.get("name")).mass[0])
                                       for link in links), .110, places=12)
        single = ET.parse(ROOT / "urdf/urdf/front_right.urdf").getroot()
        for link in single.findall("link"):
            if link.get("name") == "base":
                self.assertIsNone(link.find("inertial"))
                continue
            matching = source.find(f"link[@name='{link.get('name')}']/inertial")
            self.assertEqual(ET.tostring(link.find("inertial")), ET.tostring(matching))
        # The compiled principal inertias must remain physical after mass scaling.
        for body in range(1, model.nbody):
            moments = model.body_inertia[body]
            self.assertTrue(np.all(moments > 0))
            self.assertLessEqual(float(moments.max()), float(moments.sum()-moments.max())+1e-12)

    def test_unchanged_tree_and_calibrated_frames_for_all_legs(self):
        original = URDF.read_bytes()
        sim = self.sim
        pose = {s: .17 if s.endswith("1") else .65 for s in SERVOS}
        sim.initial = np.array([pose[s] for s in SERVOS])
        sim.reset()
        robot = AllLegModel(dict(zip(SERVOS, sim.bounds)))
        for leg in robot.legs:
            transforms, _ = leg.transforms(pose)
            for link, transform in transforms.items():
                actual = sim.data.body(link)
                np.testing.assert_allclose(actual.xpos, transform[:3, 3]+[0, 0, .16], atol=1e-10)
                np.testing.assert_allclose(actual.xmat.reshape(3, 3), transform[:3, :3], atol=1e-10)
        for joint in ET.parse(URDF).getroot().findall("joint"):
            child = sim.model.body(joint.find("child").get("link"))
            parent = sim.model.body(joint.find("parent").get("link"))
            self.assertEqual(child.parentid[0], parent.id)
        self.assertEqual(sim.model.neq, 4)
        self.assertEqual(sim.model.ntendon, 0)
        self.assertEqual(sim.model.nu, 12)
        self.assertEqual(URDF.read_bytes(), original)
        sim.initial = np.array([0 if s.endswith("1") else .55 for s in SERVOS])

    def test_motor_tracking_torque_release_and_coupling_under_load(self):
        sim = self.sim
        # The knee linkage stiffness comes from the profile's worst-case knee_solref.
        time_constant = float(bounds_profile()["mechanism"]["knee_solref"].split()[0])
        np.testing.assert_allclose(sim.model.eq_solref[:, 0], time_constant, atol=1e-12)
        sim.command(["servo_11", "servo_13"], [.2, .7], 100, 1023)
        sim.step(round(1/sim.model.opt.timestep))
        self.assertLess(abs(sim.positions[0]-.2), .025)
        self.assertLess(abs(sim.positions[2]-.7), .025)
        for follower, driver, multiplier, offset in sim.mimics:
            q1 = sim.data.qpos[sim.model.joint(follower).qposadr[0]]
            q2 = sim.data.qpos[sim.model.joint(driver).qposadr[0]]
            self.assertLess(abs(q1-multiplier*q2-offset), .01)
        self.assertLessEqual(np.max(abs(sim.data.ctrl)), 1.8)
        sim.enabled.fill(False)
        before = sim.positions.copy()
        sim.step(100)
        self.assertTrue(np.all(sim.data.ctrl == 0))
        self.assertGreater(np.max(abs(sim.positions-before)), .01)

    def test_ax18a_urdf_limits_and_actual_motor_effort(self):
        from simulation.actuator import NO_LOAD_SPEED, STALL_TORQUE

        for path in (URDF, ROOT / "urdf/urdf/front_right.urdf"):
            for joint in ET.parse(path).getroot().findall("joint"):
                if joint.find("mimic") is not None or joint.get("type") == "fixed":
                    continue
                self.assertEqual(float(joint.find("limit").get("effort")), STALL_TORQUE)
                self.assertAlmostEqual(float(joint.find("limit").get("velocity")), NO_LOAD_SPEED)
        sim = self.sim
        for raw, fraction in ((0, 0.), (512, 512/1023), (1023, 1.)):
            with self.subTest(torque_limit=raw):
                sim.reset()
                # Saturate the actual physics motor with a large stationary error.
                sim.command(SERVOS, np.ones(12), 1023, raw)
                sim.reference[:] = sim.targets
                sim.step()
                expected = np.full(12, STALL_TORQUE*fraction)
                expected[sim.x3_indices] /= sim.x3_worst_case_factor
                np.testing.assert_allclose(abs(sim.data.qfrc_actuator[sim.vadr]), expected, atol=1e-12)
                self.assertTrue(np.all(abs(sim.data.actuator_force[sim.aids]) <= STALL_TORQUE))
                self.assertTrue(np.all(sim.speeds <= NO_LOAD_SPEED))

    def test_reset_and_reference_speed(self):
        sim = self.sim
        sim.command(SERVOS, np.ones(12), 10, 500)
        initial = sim.reference.copy()
        sim.step(1)
        from simulation.engine import SPEED_UNIT
        self.assertLessEqual(np.max(abs(sim.reference-initial)), 10*SPEED_UNIT*.002+1e-12)
        sim.step(100)
        sim.reset()
        np.testing.assert_allclose(sim.positions, sim.initial, atol=1e-12)
        self.assertEqual(sim.data.time, 0)
        self.assertTrue(np.all(sim.data.qvel == 0))

    def test_saved_rest_and_stand_track_with_correct_extension(self):
        sim = self.sim
        feet = {}
        for name in ("rest", "stand", "newStand"):
            pose = json.loads((ROOT / "snapshots" / f"{name}.json").read_text())["positions"]
            sim.command(SERVOS, [pose[s] for s in SERVOS], 100, 1023)
            sim.step(1000)
            np.testing.assert_allclose(sim.positions, [pose[s] for s in SERVOS], atol=.025)
            self.assertLess(np.max(abs(sim.velocities)), .1)
            robot = AllLegModel(dict(zip(SERVOS, sim.bounds)))
            feet[name] = np.array([leg.foot_position(dict(zip(SERVOS, sim.positions)))
                                   for leg in robot.legs])
        self.assertTrue(np.all(feet["rest"][:, 2]-feet["stand"][:, 2] > .035))
        self.assertTrue(np.all(feet["newStand"][:, 0]-feet["rest"][:, 0] < -.05))

    def test_individual_hip_and_shoulder_motors_follow_symmetric_directions(self):
        sim = self.sim
        sim.step(500)
        before_q = sim.positions.copy()
        bodies = [leg.foot_link for leg in AllLegModel(dict(zip(SERVOS, sim.bounds))).legs]
        before = np.array([sim.data.body(name).xpos.copy() for name in bodies])
        targets = sim.initial.copy()
        targets[::3] += .1
        sim.command(SERVOS, targets, 100, 1023)
        sim.step(500)
        np.testing.assert_allclose(sim.positions[::3]-before_q[::3], .1, atol=.02)
        after = np.array([sim.data.body(name).xpos.copy() for name in bodies])
        self.assertTrue(np.all((after[:, 1]-before[:, 1])*[-1, -1, 1, 1] > 0))
        sim.reset()
        sim.step(500)
        # Use the actual foot point rather than link origin for shoulder motion.
        robot = AllLegModel(dict(zip(SERVOS, sim.bounds)))
        before = [leg.foot_position(dict(zip(SERVOS, sim.positions)))[0] for leg in robot.legs]
        targets = sim.initial.copy()
        targets[1::3] += .1
        sim.command(SERVOS, targets, 100, 1023)
        sim.step(500)
        np.testing.assert_allclose(sim.positions[1::3], targets[1::3], atol=.02)
        after = [leg.foot_position(dict(zip(SERVOS, sim.positions)))[0] for leg in robot.legs]
        self.assertTrue(np.all(np.array(after)-before < -.005))

    def test_free_body_ground_contact_and_timestep_consistency(self):
        results = []
        for dt in (.002, .001):
            sim = Simulation(timestep=dt)
            sim.step(round(2/dt))
            metrics = sim.metrics()
            self.assertGreater(metrics["contacts"], 0)
            self.assertGreater(metrics["height"], .09)
            self.assertLess(metrics["height"], .16)
            self.assertLess(metrics["tilt"], .3)
            results.append(metrics["height"])
        self.assertLess(abs(results[0]-results[1]), .01)

    def test_separate_legs_generate_self_collision_contacts(self):
        sim = self.sim
        pose = np.random.default_rng(1).uniform(sim.bounds[:, 0], sim.bounds[:, 1])
        sim.data.qpos[sim.qadr] = pose * sim.gains + sim.offsets
        for follower, driver, multiplier, offset in sim.mimics:
            sim.data.qpos[sim.model.joint(follower).qposadr[0]] = (
                multiplier * sim.data.qpos[sim.model.joint(driver).qposadr[0]] + offset)
        sim.mj.mj_forward(sim.model, sim.data)

        def cross_leg_contacts():
            contacts = []
            for index in range(sim.data.ncon):
                contact = sim.data.contact[index]
                first = sim.mj.mj_id2name(
                    sim.model, sim.mj.mjtObj.mjOBJ_GEOM, contact.geom1) or ""
                second = sim.mj.mj_id2name(
                    sim.model, sim.mj.mjtObj.mjOBJ_GEOM, contact.geom2) or ""
                first_leg = next((leg for leg in LEGS if first.startswith(leg + "_")), None)
                second_leg = next((leg for leg in LEGS if second.startswith(leg + "_")), None)
                if first_leg is not None and second_leg is not None and first_leg != second_leg:
                    force = np.zeros(6)
                    sim.mj.mj_contactForce(sim.model, sim.data, index, force)
                    contacts.append((first_leg, second_leg, contact.dist, force[0]))
            return contacts

        contacts = cross_leg_contacts()
        self.assertTrue(any({first, second} == {"back_right", "back_left"}
                            for first, second, _distance, _force in contacts), contacts)
        initial_penetration = max(-distance for _first, _second, distance, _force in contacts)

        sim.step(10)
        contacts = cross_leg_contacts()
        self.assertTrue(contacts)
        self.assertGreater(max(force for _first, _second, _distance, force in contacts), 0)
        self.assertLess(max(-distance for _first, _second, distance, _force in contacts),
                        initial_penetration)


@unittest.skipUnless(HAS_MUJOCO, "Install desktop/requirements.txt")
class RuntimeTests(unittest.TestCase):
    def setUp(self):
        self.hardware = RosDataManager()
        self.sim = attach_simulation(self.hardware)
        self.router = self.hardware.controller_router
        self.worker = patch.object(self.hardware, "_ensure_worker_locked").start()
        self.sim.start(supported=True)
        self.sim.timer.stop()

    def tearDown(self):
        self.sim.stop()
        self.hardware.close()
        self.hardware.deleteLater()
        APP.sendPostedEvents(None, QEvent.Type.DeferredDelete)
        patch.stopall()

    def tick(self, count=1):
        for _ in range(count):
            self.sim._last -= .01
            self.sim.tick()

    def test_animation_pause_reset_and_hardware_isolation(self):
        player = ControllerPlayback(self.router, ROOT / "snapshots", clock=self.router.clock)
        player.start("test", ROOT / "sequences/doStandUp.json", repeat=False)
        self.tick(10)
        self.assertGreater(self.sim.clock(), 0)
        self.worker.assert_not_called()
        self.assertTrue(self.hardware._commands.empty())
        self.sim.paused = True
        clock, phase, deadline = self.sim.clock(), player.phase, player.deadline
        self.tick(20)
        player.tick()
        self.assertEqual((self.sim.clock(), player.phase, player.deadline), (clock, phase, deadline))
        self.sim.reset()
        self.assertIsNone(player.owner)
        self.assertEqual(self.sim.clock(), 0)
        self.assertFalse(self.sim._commands)
        player.close()
        player.deleteLater()

    def test_destination_switch_cancels_pending_simulation(self):
        player = ControllerPlayback(self.router, ROOT / "snapshots", clock=self.router.clock)
        player.snapshot(ROOT / "snapshots/stand.json")
        self.assertTrue(self.sim._commands)
        self.router.select("hardware")
        self.assertFalse(self.sim._commands)
        self.assertFalse(player.pending)
        self.assertFalse(self.router.servo_limits.available)
        self.worker.assert_not_called()
        player.close()
        player.deleteLater()

    def test_existing_standup_and_recorded_timeline_complete(self):
        player = ControllerPlayback(self.router, ROOT / "snapshots", clock=self.router.clock)
        messages = []
        player.status_changed.connect(messages.append)
        for name in ("doStandUp.json", "FrontSteps_working.json"):
            self.sim.reset()
            self.sim.paused = False
            messages.clear()
            player.start("test", ROOT / "sequences" / name, repeat=False)
            for _ in range(4000):
                self.tick()
                player.tick()
                if player.owner is None:
                    break
            self.assertIsNone(player.owner)
            self.assertEqual(messages[-1], "Sequence finished", messages)
        self.worker.assert_not_called()
        player.close()
        player.deleteLater()

    def test_policy_export_validation_stale_feedback_and_release(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "policy.json"
            doc = policy_document(self.sim.engine)
            doc["training_commands"] = [
                [.04, 0., 0.], [-.04, 0., 0.],
                [0., .03, 0.], [0., -.03, 0.],
                [0., 0., .2], [0., 0., -.2],
            ]
            path.write_text(json.dumps(doc))
            runner = PolicyRunner(self.router)
            runner.start("button", path, command_key="policy_turn_left")
            np.testing.assert_allclose(runner.command, [0., 0., .2])
            self.sim.paused = True
            runner.started -= 5
            runner.tick()
            self.assertEqual(runner.owner, "button")
            self.sim.paused = False
            self.sim.feedback()
            runner.tick()
            self.assertIsNotNone(runner.pending)
            self.tick()
            runner.received -= 1
            runner.tick()
            self.assertIsNone(runner.owner)
            runner.start("button", path)
            self.sim.feedback()
            runner.tick()
            runner.release("button")
            self.assertFalse(self.sim._commands)
            self.worker.assert_not_called()
            doc["signature"] = "changed calibration"
            path.write_text(json.dumps(doc))
            with self.assertRaises(ValueError):
                Policy(path)
            runner.deleteLater()

    def test_tab_constructs_and_starts_without_ros(self):
        from tabs.simulation.mujoco_tab import MuJoCoTab
        tab = MuJoCoTab(self.hardware)
        self.worker.assert_not_called()
        self.assertEqual(tab.manager, self.sim)
        tab.shutdown()
        tab.deleteLater()

    def test_drop_reset_disables_every_motor_resumes_and_falls(self):
        self.sim.start(height=.3)
        self.sim.timer.stop()
        self.assertFalse(self.sim.engine.enabled.any())
        self.sim.engine.command(SERVOS, self.sim.engine.initial, 100, 1023)
        self.assertTrue(self.sim.engine.enabled.all())
        self.router.publish_joint_command(["servo_11"], [.1], 100, 1023)
        self.sim.paused = True
        self.sim.reset(drop_height=.4)
        engine = self.sim.engine
        self.assertFalse(self.sim.paused)
        self.assertFalse(engine.enabled.any())
        self.assertFalse(self.sim._commands)
        self.assertTrue(np.all(engine.data.qvel == 0))
        self.assertTrue(np.all(engine.data.ctrl == 0))
        self.assertAlmostEqual(engine.metrics()["height"], .4)
        self.assertEqual(engine.model.opt.gravity[2], -9.81)
        engine.step(round(.1/engine.model.opt.timestep))
        self.assertLess(engine.metrics()["height"], .37)
        self.assertTrue(np.all(engine.data.ctrl == 0))
        self.worker.assert_not_called()

    def test_animation_library_click_switch_and_saved_sequence_lifecycle(self):
        from tabs.simulation.mujoco_tab import MuJoCoTab

        tab = MuJoCoTab(self.hardware)
        try:
            self.assertEqual([tab.tabs.tabText(i) for i in range(tab.tabs.count())],
                             ["Animations", "Walking / RL"])
            library = tab.animation_lists["snapshots"]
            self.assertEqual(library.count(), len(list((ROOT / "snapshots").rglob("*.json"))))
            self.assertTrue(any("recordings/" in library.item(i).text() for i in range(library.count())))
            stand = next(library.item(i) for i in range(library.count())
                         if library.item(i).text() == "stand.json")
            rest = next(library.item(i) for i in range(library.count())
                        if library.item(i).text() == "rest.json")
            before = self.sim.engine.data.qpos.copy()
            library.itemClicked.emit(stand)
            first_commands = set(self.sim._commands)
            self.assertTrue(first_commands)
            library.itemClicked.emit(rest)
            self.assertFalse(first_commands & self.sim._commands.keys())
            np.testing.assert_array_equal(self.sim.engine.data.qpos, before)
            self.tick()
            self.assertTrue(self.sim.engine.enabled.all())
            tab.animation_filter.setText("stand.json")
            self.assertFalse(stand.isHidden())
            self.assertTrue(rest.isHidden())
            with tempfile.TemporaryDirectory() as folder:
                path = Path(folder) / "wait.json"
                document = {"kind": "saprog_timeline", "schema_version": 2,
                            "steps": [{"kind": "wait", "seconds": .01}],
                            "loop": True, "on_end": "off"}
                path.write_text(json.dumps(document))
                tab.play_animation("sequences", str(path))
                self.assertTrue(tab.playback.repeat)
                tab.stop_motion()
                document["loop"] = False
                path.write_text(json.dumps(document))
                tab.play_animation("sequences", str(path))
                self.tick(3)
                tab.playback.tick()
                self.tick()
                self.assertIsNone(tab.playback.owner)
                self.assertFalse(self.sim.engine.enabled.any())
            self.worker.assert_not_called()
        finally:
            tab.shutdown()
            tab.deleteLater()


class PreviewCameraTests(unittest.TestCase):
    def test_mouse_orbit_wheel_zoom_and_paused_repaint(self):
        from tabs.simulation.mujoco_tab import MuJoCoTab

        tab = MuJoCoTab()
        tab.resize(1100, 700)
        tab.show()
        APP.processEvents()
        tab.manager.paused = True
        try:
            with patch.object(tab, "render_view") as render:
                # The timer resolves the slot connected during construction;
                # spy on its requests separately from actual OpenGL rendering.
                tab.preview.orbit_requested.connect(lambda *_: render())
                QTest.mousePress(tab.preview, Qt.MouseButton.LeftButton, pos=QPoint(100, 100))
                QTest.mouseMove(tab.preview, QPoint(140, 120))
                QTest.mouseRelease(tab.preview, Qt.MouseButton.LeftButton, pos=QPoint(140, 120))
                self.assertEqual(tab.azimuth.value(), 115.)
                self.assertEqual(tab.elevation, -35.)
                self.assertIsNone(tab.preview.drag)
                self.assertTrue(tab.camera_timer.isActive())
                render.assert_called_once()
            distance = tab.zoom.value()
            for delta, expected in ((120, distance*.9), (-120, distance)):
                event = QWheelEvent(QPointF(100, 100), QPointF(100, 100), QPoint(),
                                    QPoint(0, delta), Qt.MouseButton.NoButton,
                                    Qt.KeyboardModifier.NoModifier, Qt.ScrollPhase.NoScrollPhase, False)
                QApplication.sendEvent(tab.preview, event)
                self.assertAlmostEqual(tab.zoom.value(), expected, places=3)
                self.assertTrue(event.isAccepted())
            tab.orbit_view(1000, 1000)
            self.assertEqual(tab.elevation, 85.)
            tab.orbit_view(-1000, -1000)
            self.assertEqual(tab.elevation, -85.)
            self.assertGreaterEqual(tab.azimuth.value(), 0)
            self.assertLess(tab.azimuth.value(), 360)
            self.assertEqual(tab.manager.clock(), 0)
        finally:
            tab.shutdown()
            tab.close()
            tab.deleteLater()
            APP.sendPostedEvents(None, QEvent.Type.DeferredDelete)


class PolicyContractTests(unittest.TestCase):
    def test_ax18a_torque_limit_and_speed_envelope_are_independent_ceilings(self):
        from simulation.actuator import NO_LOAD_SPEED, STALL_TORQUE, torque_capacity

        velocity = np.array([0., .5, 1., 1.5])*NO_LOAD_SPEED
        np.testing.assert_allclose(torque_capacity(np.ones(4), velocity, 1.),
                                   [1.8, .9, 0., 0.])
        # A 50% torque limit caps output at 0.9 N m rather than multiplying
        # the half-speed envelope down again to 0.45 N m.
        np.testing.assert_allclose(torque_capacity(np.ones(4), velocity, .5),
                                   [.9, .9, 0., 0.])
        np.testing.assert_allclose(torque_capacity(-np.ones(4), -velocity, .5),
                                   [.9, .9, 0., 0.])
        np.testing.assert_allclose(torque_capacity(-np.ones(4), velocity, .5), .9)
        np.testing.assert_array_equal(torque_capacity(np.ones(4), velocity, 0.), np.zeros(4))
        self.assertEqual(STALL_TORQUE, 1.8)

    def test_finite_observation_and_rate_limited_targets(self):
        obs = observation(np.zeros(12), np.zeros(12), np.zeros(12), [.1, 0, 0])
        self.assertEqual(obs.shape, (39,))
        phased = observation(np.zeros(12), np.zeros(12), np.zeros(12), [.1, 0, 0],
                            phase=np.pi/4)
        self.assertEqual(phased.shape, (41,))
        np.testing.assert_allclose(phased[:39], obs)
        np.testing.assert_allclose(phased[39:], [np.sqrt(.5), np.sqrt(.5)], atol=1e-6)
        with self.assertRaisesRegex(ValueError, "Gait phase"):
            observation(np.zeros(12), np.zeros(12), np.zeros(12), [.1, 0, 0],
                        phase=float("nan"))
        limits = np.tile([-.2, .2], (12, 1))
        targets = action_targets(np.ones(12), np.zeros(12), limits)
        self.assertTrue(np.all(targets <= .2))
        self.assertTrue(np.all(targets <= POLICY_SPEED*.111*2*np.pi/60*PERIOD+1e-12))
        with self.assertRaises(ValueError):
            action_targets(np.full(12, np.nan), np.zeros(12), limits)

    def test_gait_clock_follows_commanded_cadence_and_wraps(self):
        command = (.1, .05, .2)
        frequency = gait_frequency(command)
        step = advance_gait_phase(0., command)
        self.assertAlmostEqual(step, 2*np.pi*frequency*PERIOD)
        self.assertLess(gait_frequency((0., 0., 0.)), frequency)
        self.assertLess(frequency, gait_frequency((.2, .05, .4)))
        wrapped = advance_gait_phase(2*np.pi-step/2, command)
        self.assertGreaterEqual(wrapped, 0.)
        self.assertLess(wrapped, 2*np.pi)
        self.assertAlmostEqual(wrapped, step/2)

    @unittest.skipUnless(HAS_MUJOCO and importlib.util.find_spec("stable_baselines3"),
                         "Install optional RL dependencies")
    def test_gym_contract_and_export_matches_ppo_inference(self):
        import torch
        from simulation.environment import WalkingEnv
        from simulation.policy import export_policy
        from simulation.train import initialize_actor_from_policy
        from stable_baselines3 import PPO
        from stable_baselines3.common.env_checker import check_env

        env = WalkingEnv(randomize=False)
        check_env(env)
        self.assertEqual(tuple(env.observation_space.shape), (188,))
        agent = PPO("MlpPolicy", env, seed=7, n_steps=8, batch_size=4, device="cpu",
                    policy_kwargs={"net_arch": {"pi": [64, 64], "vf": [64, 64]}})
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "export.json"
            export_policy(agent, env, path)
            document = json.loads(path.read_text())
            self.assertEqual(document["schema_version"], 3)
            self.assertEqual(np.asarray(document["layers"][0]["weight"]).shape, (64, 188))
            self.assertEqual(document["training_commands"],
                             [list(command) for command in env.commands])
            policy = Policy(path)
            self.assertEqual(policy.observation_size, 188)
            warm_agent = PPO("MlpPolicy", env, seed=8, n_steps=8, batch_size=4, device="cpu",
                             policy_kwargs={"net_arch": {"pi": [64, 64], "vf": [64, 64]}})
            self.assertEqual(initialize_actor_from_policy(warm_agent, policy, torch),
                             agent.num_timesteps)
            source_layers = [
                module for module in agent.policy.mlp_extractor.policy_net
                if isinstance(module, torch.nn.Linear)
            ] + [agent.policy.action_net]
            warm_layers = [
                module for module in warm_agent.policy.mlp_extractor.policy_net
                if isinstance(module, torch.nn.Linear)
            ] + [warm_agent.policy.action_net]
            for source, warm in zip(source_layers, warm_layers):
                np.testing.assert_array_equal(source.weight.detach().cpu().numpy(),
                                              warm.weight.detach().cpu().numpy())
                np.testing.assert_array_equal(source.bias.detach().cpu().numpy(),
                                              warm.bias.detach().cpu().numpy())
            obs, _ = env.reset(seed=7)
            for _ in range(10):
                action, _ = agent.predict(obs, deterministic=True)
                np.testing.assert_allclose(policy.predict(obs), action, atol=1e-7)
                obs, _, terminated, truncated, _ = env.step(action)
                if terminated or truncated:
                    obs, _ = env.reset()
        env.close()


if __name__ == "__main__":
    unittest.main()
