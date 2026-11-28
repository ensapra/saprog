"""Unified Controller leg actions, Cartesian paths and command ownership."""

# ruff: noqa: E402 -- configure Qt and the desktop import path first.

import json
import os
import sys
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np
import test_controller
from tabs.controller.leg_lift import LEG_DIRECTIONS, AllLegModel, MappedLegJoystick
from tabs.leg_test.joystick import STATE_TOPIC
from test_leg_joystick import FakeManager, dispose


class AllLegJoystickTests(unittest.TestCase):
    def setUp(self):
        self.manager = FakeManager()
        self.now = 100.
        self.engine = MappedLegJoystick(self.manager, clock=lambda: self.now)
        self.model = AllLegModel(self.engine.limits.bounds)
        self.seed = {m.servo: (.1 if i % 3 == 0 else .55)
                     for i, m in enumerate(self.model.mappings)}
        self.addCleanup(dispose, self.manager)
        self.addCleanup(dispose, self.engine)
        self.addCleanup(self.engine.stop)

    def report(self, pose):
        self.manager.message_received.emit(STATE_TOPIC, {
            "name": list(pose), "position": list(pose.values()),
        })

    def step(self, direction=(0., 0., 0.)):
        self.now += .05
        self.engine.update_input(direction, set())
        self.engine.tick()

    def arm(self):
        self.engine.update_input((0., 0., 0.), set())
        self.engine.start(self.model, self.seed, hardware=True, require_button=False)
        self.report(self.seed)
        self.step()
        self.assertTrue(self.engine.neutral)

    def test_all_six_directions_move_every_foot_from_its_measured_pose(self):
        for kind, direction in LEG_DIRECTIONS.items():
            with self.subTest(kind=kind):
                self.arm()
                self.manager.publish_joint_command.reset_mock()
                self.manager.publish_joint_command.assert_not_called()
                origins = [leg.foot_position(self.seed) for leg in self.model.legs]
                self.step(direction)
                command = self.manager.publish_joint_command.call_args.args
                self.assertEqual(set(command[0]), set(self.seed))
                self.assertEqual(len(command[2]), 12)
                for leg, origin in zip(self.model.legs, origins):
                    np.testing.assert_allclose(leg.foot_position(self.engine.pose)-origin,
                                               np.asarray(direction)*.0005, atol=1e-6)
                self.engine.stop()

    def test_missing_one_leg_feedback_prevents_every_command(self):
        self.engine.update_input((0., 0., 0.), set())
        self.engine.start(self.model, self.seed, hardware=True, require_button=False)
        self.report({s: v for s, v in self.seed.items() if not s.startswith("servo_4")})
        self.step((0., 0., 1.))
        self.manager.publish_joint_command.assert_not_called()
        self.now += 6
        self.engine.tick()
        self.assertFalse(self.engine.active)

    def test_up_and_down_use_observed_shoulder_and_crank_directions_on_both_sides(self):
        # Saved rest/stand poses establish increasing crank angles as folding.
        # Up must increase the crank on both sides, independently of FK/IK agreeing.
        # Shoulder sign can change with geometry near an extension extremum.
        for shoulder, crank in ((.55, .55), (.5, .4), (1., .75)):
            for kind, sign in (("legs_up", -1.), ("legs_down", 1.)):
                with self.subTest(pose=(shoulder, crank), action=kind):
                    self.seed = {
                        m.servo: (0., shoulder, crank)[i % 3]
                        for i, m in enumerate(self.model.mappings)
                    }
                    self.arm()
                    self.step(LEG_DIRECTIONS[kind])
                    for servo in ("servo_13", "servo_23", "servo_33", "servo_43"):
                        self.assertGreater(-sign*(self.engine.pose[servo]-self.seed[servo]), 0.)
                    if shoulder < .75:
                        for servo in ("servo_12", "servo_22", "servo_32", "servo_42"):
                            self.assertGreater(-sign*(self.engine.pose[servo]-self.seed[servo]), 0.)
                    self.engine.stop()

    def test_saved_rest_folds_and_stand_extends_all_four_legs(self):
        root = Path(__file__).resolve().parents[2] / "snapshots"
        rest = json.loads((root / "rest.json").read_text())["positions"]
        stand = json.loads((root / "stand.json").read_text())["positions"]
        for leg in self.model.legs:
            with self.subTest(leg=leg.leg):
                self.assertGreater(leg.foot_position(rest)[2]-leg.foot_position(stand)[2], .04)

    def test_each_servo_has_symmetric_body_frame_motion(self):
        # These directional expectations are independent of the calibration
        # table: positive hip splays outward, shoulder swings backward, crank folds.
        for shoulder, crank in ((.35, .4), (.55, .55), (.75, .75)):
            for leg in self.model.legs:
                pose = {m.servo: (0., shoulder, crank)[i]
                        for i, m in enumerate(leg.mappings)}
                before = leg.foot_position(pose)
                for index, mapping in enumerate(leg.mappings):
                    with self.subTest(leg=leg.leg, servo=mapping.servo,
                                      pose=(shoulder, crank)):
                        moved = dict(pose)
                        moved[mapping.servo] += .01
                        delta = leg.foot_position(moved)-before
                        if index == 0:
                            outward = -1 if leg.leg.endswith("right") else 1
                            self.assertGreater(outward*delta[1], .0005)
                            self.assertGreater(delta[2], 0.)
                            self.assertAlmostEqual(delta[0], 0., delta=1e-9)
                        elif index == 1:
                            self.assertLess(delta[0], -.0005)
                            self.assertAlmostEqual(delta[1], 0., delta=1e-9)
                        else:
                            self.assertGreater(delta[2], .0005)
                            self.assertAlmostEqual(delta[1], 0., delta=1e-9)

    def test_rest_to_newstand_isolates_shoulder_direction_on_every_leg(self):
        root = Path(__file__).resolve().parents[2] / "snapshots"
        rest = json.loads((root / "rest.json").read_text())["positions"]
        newstand = json.loads((root / "newStand.json").read_text())["positions"]
        for leg in self.model.legs:
            with self.subTest(leg=leg.leg):
                hip, shoulder, crank = leg.mappings
                self.assertEqual(rest[hip.servo], newstand[hip.servo])
                self.assertEqual(rest[crank.servo], newstand[crank.servo])
                self.assertGreater(newstand[shoulder.servo], rest[shoulder.servo])
                self.assertEqual((shoulder.gain, shoulder.offset), (1., 0.))
                self.assertLess(leg.foot_position(newstand)[0]-leg.foot_position(rest)[0], -.06)

    def test_corrected_snapshot_preserves_start_pose_and_vertical_sweeps(self):
        path = Path(__file__).resolve().parents[2] / "snapshots/VerticalJogReady.json"
        snapshot = json.loads(path.read_text(encoding="utf-8"))["positions"]
        self.assertTrue(self.model.in_limits(snapshot))
        for leg in self.model.legs:
            foot = leg.foot_position(snapshot)
            self.assertAlmostEqual(foot[0], .09 if leg.leg.startswith("front") else -.09,
                                   delta=1e-6)
            self.assertAlmostEqual(foot[2], -.12, delta=1e-6)
            self.assertEqual(snapshot[leg.mappings[0].servo], 0.)
        for sign in (-1., 1.):
            pose = dict(snapshot)
            target = self.model.foot_position(pose)
            origins = [leg.foot_position(pose) for leg in self.model.legs]
            for tick in range(40):
                pose, target = self.model.cartesian_jog(
                    [0., 0., sign*.0005], pose, target=target, max_joint_step=.05,
                )
                self.assertAlmostEqual(target[2], sign*(tick+1)*.0005, places=9)
                for leg, origin in zip(self.model.legs, origins):
                    np.testing.assert_allclose(leg.foot_position(pose)-origin, target,
                                               atol=1e-6)

    def test_center_cancels_pending_and_stale_feedback_stops_whole_group(self):
        self.arm()
        self.step((0., 0., 1.))
        pending = self.engine.pending
        self.step()
        self.manager.cancel_commands.assert_called_with([pending])
        self.now += 3
        self.engine.tick()
        self.assertFalse(self.engine.active)

    def test_one_blocked_leg_holds_the_whole_group(self):
        self.model.foot_position(self.seed)
        with patch.object(self.model.legs[-1], "solve", side_effect=ValueError("limit")):
            pose, target = self.model.cartesian_jog([.001, .001, .001], self.seed)
        self.assertEqual(pose, self.seed)
        np.testing.assert_array_equal(target, np.zeros(3))

    def test_one_leg_boundary_shortens_the_shared_step(self):
        self.model.foot_position(self.seed)
        solve = self.model.legs[-1].solve
        def limited(target, seed, **kwargs):
            if target[2]-self.model.origins[-1][2] > .0003:
                raise ValueError("boundary")
            return solve(target, seed, **kwargs)
        with patch.object(self.model.legs[-1], "solve", side_effect=limited):
            pose, target = self.model.cartesian_jog([0., 0., .001], self.seed)
        self.assertAlmostEqual(target[2], .00025)
        for leg, origin in zip(self.model.legs, self.model.origins):
            np.testing.assert_allclose(leg.foot_position(pose)-origin, target, atol=1e-6)


class ControllerLegLiftTests(unittest.TestCase):
    setUp = test_controller.ControllerTest.setUp
    make_tab = test_controller.ControllerTest.make_tab
    map = test_controller.ControllerTest.map
    write_sequence = test_controller.ControllerTest.write_sequence

    def mapped_tab(self):
        tab = self.make_tab()
        tab.monitor.select(42)
        tab._build_rows([(f"button:{i}", f"Button {i+1}") for i in range(3)] + [
            (f"axis:{i}:{sign}", f"Axis {i+1} {sign}")
            for i in range(3) for sign in ("-", "+")
        ])
        tab._axes_changed((0., 0., 0.))
        tab._inputs_changed(set())
        return tab

    def test_six_actions_use_existing_mapping_rows_and_persist(self):
        tab = self.mapped_tab()
        for key, kind in zip((k for k in tab.rows if k.startswith("axis:")), LEG_DIRECTIONS):
            self.map(tab, key, kind)
            self.assertEqual(tab._mapping(key)["kind"], kind)
            self.assertFalse(tab.rows[key][2].isEnabled())
        restored = self.mapped_tab()
        for key in tab.rows:
            self.assertEqual(restored.rows[key][1].currentData(), tab.rows[key][1].currentData())
        self.assertFalse(hasattr(tab, "leg_lift_toggle"))

    def test_axis_motion_starts_without_buttons_and_waits_for_feedback(self):
        tab = self.mapped_tab()
        self.map(tab, "axis:1:-", "legs_up")
        tab._leg_tick()
        tab._axes_changed((0., -.5, 0.))
        tab._leg_tick()
        self.assertTrue(tab.leg_motion.active)
        self.assertFalse(tab.leg_motion.require_button)
        self.assertEqual(self.manager.commands, [])
        self.assertEqual(tab.leg_motion.model.x1_servos, ())

    def test_held_axis_at_selection_or_stop_requires_centering(self):
        tab = self.mapped_tab()
        self.map(tab, "axis:0:+", "legs_right")
        tab._axes_changed((1., 0., 0.))
        tab._leg_tick()
        self.assertFalse(tab.leg_motion.active)
        tab._axes_changed((0., 0., 0.))
        tab._leg_tick()
        tab._axes_changed((1., 0., 0.))
        tab._leg_tick()
        self.assertTrue(tab.leg_motion.active)
        tab._stop()
        tab._leg_tick()
        self.assertFalse(tab.leg_motion.active)

    def test_axis_deflection_deadzone_opposites_and_diagonal_speed(self):
        tab = self.mapped_tab()
        self.map(tab, "axis:0:+", "legs_right")
        self.map(tab, "axis:0:-", "legs_left")
        self.map(tab, "axis:1:-", "legs_up")
        for axes, expected in (
            ((.1, -.1, 0.), (0., 0., 0.)),
            ((.575, 0., 0.), (0., -.5, 0.)),
            ((-1., 0., 0.), (0., 1., 0.)),
            ((1., -1., 0.), (0., -2**-.5, 2**-.5)),
        ):
            tab._axes_changed(axes)
            np.testing.assert_allclose(tab._read_leg_input()[0], expected, atol=1e-12)

    def test_buttons_work_and_opposite_actions_cancel(self):
        tab = self.mapped_tab()
        self.map(tab, "button:0", "legs_up")
        self.map(tab, "button:1", "legs_down")
        tab._inputs_changed({"button:0"})
        self.assertEqual(tab._read_leg_input()[0], (0., 0., 1.))
        tab._inputs_changed({"button:0", "button:1"})
        self.assertEqual(tab._read_leg_input()[0], (0., 0., 0.))

    def test_current_device_state_is_sampled_without_new_display_events(self):
        tab = self.mapped_tab()
        self.map(tab, "axis:0:+", "legs_forward")
        tab.monitor.read_state = Mock(return_value=((.575, 0., 0.), set()))
        np.testing.assert_allclose(tab._read_leg_input()[0], (.5, 0., 0.))
        tab.monitor.read_state.assert_called_once()

    def test_snapshot_takes_control_and_torque_off_blocks_held_leg_axis(self):
        tab = self.mapped_tab()
        self.map(tab, "button:1", "snapshot", self.pose)
        self.map(tab, "button:2", "torque_off")
        self.map(tab, "axis:0:+", "legs_forward")
        tab.leg_motion.active = True
        tab._inputs_changed({"button:1"})
        self.assertFalse(tab.leg_motion.active)
        self.assertEqual(self.manager.commands[-1][1], "position")
        tab._axes_changed((1., 0., 0.))
        tab._inputs_changed({"button:2"})
        tab._leg_tick()
        self.assertFalse(tab.leg_motion.active)
        self.assertEqual(self.manager.commands[-1][1], "release_all")
        tab._inputs_changed(set())
        tab._leg_tick()
        self.assertFalse(tab.leg_motion.active)


if __name__ == "__main__":
    unittest.main()
