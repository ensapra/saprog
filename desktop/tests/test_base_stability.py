"""Base stability: toe-only foot contacts, knee contacts, sag/tilt costs, trot switch counting."""

import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from simulation.environment import (  # noqa: E402
    ALTERNATION_WINDOW,
    LEGS,
    SAG_SCALE,
    DiagonalAlternations,
    WalkingEnv,
    base_stability_cost,
    contact_states,
    knee_contacts,
)
from simulation.policy import PERIOD  # noqa: E402


def leg_link_sim(contact_y):
    """One lower-leg hull (geom 1 on body 1, identity frame) touching the floor at link y."""
    return SimpleNamespace(
        floor_id=0,
        model=SimpleNamespace(geom_bodyid=np.array([0, 1])),
        data=SimpleNamespace(
            ncon=1, xmat=np.tile(np.eye(3).ravel(), (2, 1)), xpos=np.zeros((2, 3)),
            contact=[SimpleNamespace(geom1=0, geom2=1, pos=np.array([0., contact_y, 0.]))]))


class ContactClassificationTests(unittest.TestCase):
    def test_toe_contact_is_a_foot(self):
        sim = leg_link_sim(-.11)
        self.assertEqual(contact_states(sim, {"leg": np.array([1])}), {"leg": True})
        self.assertEqual(knee_contacts(sim, {"leg": np.array([1])}), {"leg": False})

    def test_knee_end_on_the_floor_is_grounded_and_reported_as_knee(self):
        # Not a swing either: a knee-resting leg must not fake the lifted half of a trot.
        sim = leg_link_sim(-.003)
        self.assertEqual(contact_states(sim, {"leg": np.array([1])}), {"leg": True})
        self.assertEqual(knee_contacts(sim, {"leg": np.array([1])}), {"leg": True})

    def test_model_stand_rests_on_four_toes(self):
        env = WalkingEnv(randomize=False)
        self.addCleanup(env.close)
        env.reset(options={"command": (0., 0., 0.)})
        for _ in range(10):
            _, _, _, _, info = env.step(np.zeros(12))
        self.assertEqual(env._contacts(), {leg: True for leg in LEGS})
        self.assertEqual(info["knee_contacts"], 0)


class BaseStabilityCostTests(unittest.TestCase):
    def test_nominal_stand_costs_nothing(self):
        self.assertEqual(base_stability_cost(.121, .121, 0., 0), (0., 0.))
        # Standing taller than the settled stand is not sag.
        self.assertEqual(base_stability_cost(.13, .121, 0., 0)[1], 0.)

    def test_sag_tilt_and_knees_each_cost_more(self):
        base = base_stability_cost(.121, .121, 0., 0)[0]
        shallow = base_stability_cost(.111, .121, 0., 0)[0]
        deep = base_stability_cost(.081, .121, 0., 0)[0]
        self.assertGreater(shallow, base)
        self.assertGreater(deep, shallow)
        # The sag cost saturates at SAG_SCALE so it cannot drown out falling.
        self.assertEqual(base_stability_cost(.121-1.5*SAG_SCALE, .121, 0., 0)[0],
                         base_stability_cost(.121-2*SAG_SCALE, .121, 0., 0)[0])
        self.assertGreater(base_stability_cost(.121, .121, .3, 0)[0], base)
        self.assertGreater(base_stability_cost(.121, .121, 0., 2)[0],
                           base_stability_cost(.121, .121, 0., 1)[0])


class DiagonalAlternationTests(unittest.TestCase):
    A = {"front_right": True, "back_left": True, "back_right": False, "front_left": False}
    B = {"front_right": False, "back_left": False, "back_right": True, "front_left": True}
    ALL = dict.fromkeys(A, True)

    def test_switch_through_double_support_is_counted(self):
        switches = DiagonalAlternations()
        now = 0.
        for sample in (self.A, self.ALL, self.ALL, self.B, self.ALL, self.A):
            now += PERIOD
            count = switches.update(sample, now)
        self.assertEqual(count, 2)

    def test_stale_pair_is_forgotten_after_the_window(self):
        switches = DiagonalAlternations()
        switches.update(self.A, PERIOD)
        later = PERIOD + ALTERNATION_WINDOW + PERIOD
        switches.update(self.ALL, later)
        self.assertEqual(switches.update(self.B, later+PERIOD), 0)


if __name__ == "__main__":
    unittest.main()
