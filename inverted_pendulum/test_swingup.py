"""Checks for the swing-up policy on the CAD machine. Run: python -m unittest test_swingup"""

import unittest

import numpy as np

from built import built, load
from slider import SlidingPendulum
from swingup import SwingUp, link1_energy


def height(sim):
    """Link 1's angle above hanging, degrees (180 is the top)."""
    return np.degrees(abs((sim.theta[0] % (2 * np.pi)) - np.pi))


def run(sim, policy, seconds, dt=2e-3):
    """Returns the greatest height reached and the heights over the last quarter."""
    heights = []
    for i in range(int(seconds / dt)):
        if i % 5 == 0:
            volts = policy.volts(sim)
        sim.step(volts, dt)
        heights.append(height(sim))
    return max(heights), heights[-len(heights) // 4:]


def hanging(config, policy, push=0.05):
    sim = SlidingPendulum(config, s=policy.low)
    sim.hang()
    sim.theta[0] += push
    return sim


class BuiltModel(unittest.TestCase):
    def test_matches_the_drawings(self):
        v, sim = load(), SlidingPendulum(built())
        self.assertAlmostEqual((sim.hi - sim.lo) * 1e3, v["travel"], 6)
        self.assertAlmostEqual(sim.body_m[2] * 1e3, v["carriage_mass"], 6)
        self.assertAlmostEqual(sim.body_m[1] * 1e3, v["link2_mass"] + v["rack_mass"] + 2, 6)
        self.assertAlmostEqual(sim.to_child[0] * 1e3, v["link1_length"], 6)

    def test_link1_hangs_with_joint2_down_and_slightly_heavy(self):
        sim = SlidingPendulum(built())
        along = sim.gravity_moments()[0][0]
        loaded = load()["loaded_moment"] * 1e-6  # g mm to kg m
        self.assertGreater(along, 0)
        self.assertAlmostEqual(along / loaded, 0.1, 1)  # counterbalance 0.9


class SwingUpPolicy(unittest.TestCase):
    def test_reaches_the_top_from_a_small_push(self):
        for pin, seconds in ((0.03, 50), (0.0, 110)):
            config = built(pin=pin)
            policy = SwingUp(SlidingPendulum(config), level=1.1)
            sim = hanging(config, policy)
            best, _ = run(sim, policy, seconds)
            self.assertGreater(best, 175, f"pin {pin}")
            self.assertEqual(sim.knocks, 0)

    def test_survives_wrong_weights_and_less_friction(self):
        design = built(pin=0.03)
        policy = SwingUp(SlidingPendulum(design), level=1.1)
        real = built(pin=0.03, joint_friction=2.5e-5, cell_mass=30, side_offset=0.003)
        best, _ = run(hanging(real, policy), policy, 50)
        self.assertGreater(best, 175)

    def test_brakes_when_there_is_too_much_energy(self):
        config = built(pin=0.03)
        policy = SwingUp(SlidingPendulum(config), level=0.5)
        sim = hanging(config, policy)
        sim.omega[0] = 6.0  # enough to go over the top several times
        self.assertGreater(link1_energy(sim)[0], link1_energy(sim)[1])
        _, late = run(sim, policy, 60)
        self.assertLess(max(late), 120)
        self.assertGreater(max(late), 60)


if __name__ == "__main__":
    unittest.main()
