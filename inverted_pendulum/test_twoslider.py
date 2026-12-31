"""Checks for the two-slider pendulum. Run: python -m unittest test_twoslider"""

from dataclasses import replace
import os
import tempfile
import unittest

import numpy as np

from physics import GRAVITY, Link
from slider import DRIVES, SlidingConfig, SlidingPendulum, Slug, servo_voltage
from twoslider import Spin, TwoSliderConfig, TwoSliderPendulum

IDEAL = DRIVES["Ideal"]


def lopsided(**kw):
    """Nothing symmetrical, no friction, drives that coast."""
    values = dict(
        links=[Link(0.40, 0.45, 0.5, 0.03, 0.01), Link(0.30, 0.40, 0.5, 0.0, 0.02)],
        slug=Slug(0.05, 0.25, 0.9, offset=0.004), actuator=IDEAL, rail_actuator=IDEAL,
        joint_friction=0.0, track_friction=0.0, rail_friction=0.0, drag_coefficient=0.0,
        block_mass=0.02)
    return TwoSliderConfig(**{**values, **kw})


def moving(cfg):
    sim = TwoSliderPendulum(cfg, theta=[0.7, -1.9], s=0.03, s1=-0.04)
    sim.omega = np.array([1.3, -2.1])
    sim.sdot, sim.s1dot = 0.08, 0.05
    return sim


def centres(sim, q):
    """Each body's centre, written out longhand."""
    t1, t2, s, s1 = q
    u = lambda t: np.array([-np.sin(t), np.cos(t)])
    left = lambda t: np.array([-np.cos(t), -np.sin(t)])
    joint2 = s1 * u(t1)
    return np.array([sim.to_com[0] * u(t1), joint2 + sim.to_com[1] * u(t2),
                     joint2 + s * u(t2) + sim.config.slug.offset * left(t2), joint2])


class Physics(unittest.TestCase):
    def test_kinetic_energy_matches_moving_bodies(self):
        sim = moving(lopsided())
        q, v, h = sim._pose(), sim._speeds(), 1e-6
        speed = (centres(sim, q + h * v) - centres(sim, q - h * v)) / (2 * h)
        spin = np.array([v[0], v[1], v[1], v[0]])
        kinetic = 0.5 * sim.body_m @ (speed**2).sum(1) + 0.5 * sim.body_I @ spin**2
        self.assertAlmostEqual(0.5 * v @ sim.mass_matrix() @ v, kinetic, places=9)

    def test_potential_matches_heights(self):
        sim = moving(lopsided())
        height = centres(sim, sim._pose())[:, 1]
        self.assertAlmostEqual(sim.potential(), GRAVITY * sim.body_m @ height, places=12)

    def test_energy_is_conserved(self):
        sim = moving(lopsided())
        start = sim.energy()
        for _ in range(500):
            sim.step(None, None, 2e-4)
        self.assertEqual(sim.knocks + sim.rail_knocks, 0)
        self.assertLess(abs(sim.energy() - start), 1e-8)

    def test_fixed_block_is_the_one_slider_pendulum(self):
        cfg = lopsided(block_mass=0.0)
        sim = moving(cfg)
        sim.s1dot = 0.0
        link1 = replace(cfg.links[0], child_pin=cfg.links[0].parent_pin + sim.s1 / cfg.links[0].length)
        old = SlidingPendulum(SlidingConfig(
            [link1, cfg.links[1]], 1, cfg.slug, IDEAL, joint_friction=0.0, track_friction=0.0,
            drag_coefficient=0.0), theta=sim.theta, s=sim.s)
        M, Q = sim.terms(sim.theta, sim.s, sim.omega, sim.sdot)
        M0, Q0 = old.terms(sim.theta, sim.s, sim.omega, sim.sdot)
        np.testing.assert_allclose(M[:3, :3], M0, atol=1e-14)
        np.testing.assert_allclose(Q[:3], Q0, atol=1e-14)


class Design(unittest.TestCase):
    def test_zero_configuration_is_balanced_and_stays_put(self):
        sim = TwoSliderPendulum(TwoSliderConfig(), theta=[0.6, 2.0])
        np.testing.assert_allclose(sim.balance_points(), (0.0, 0.0), atol=1e-12)
        self.assertAlmostEqual(sim.s, 0.0)
        np.testing.assert_allclose(sim.gravity_moments()[0], 0.0, atol=1e-12)
        turning = sim.terms(sim.theta, sim.s, sim.omega, sim.sdot)[1][:2]
        np.testing.assert_allclose(turning, 0.0, atol=1e-12)  # no torque on either link

    def test_moving_the_block_tips_link_1_only(self):
        sim = TwoSliderPendulum(TwoSliderConfig(), s1=0.05)
        along = sim.gravity_moments()[0]
        self.assertAlmostEqual(along[0], sim.carried * 0.05)
        self.assertAlmostEqual(along[1], 0.0)

    def test_block_stops_at_the_ends_of_its_rail(self):
        sim = TwoSliderPendulum(TwoSliderConfig())
        for _ in range(3000):
            sim.step(0.0, 6.0, 1e-3)
        self.assertAlmostEqual(sim.s1, sim.rail_hi)
        self.assertGreaterEqual(sim.rail_knocks, 1)
        self.assertEqual(sim.s1dot, 0.0)
        np.testing.assert_allclose(sim.joints()[1], sim.s1 * np.array([-np.sin(sim.theta[0]),
                                                                       np.cos(sim.theta[0])]))

    def test_save_and_load(self):
        cfg = lopsided(rail_start=0.3)
        path = os.path.join(tempfile.mkdtemp(), "design.json")
        cfg.save(path)
        self.assertEqual(TwoSliderConfig.load(path), cfg)

    def test_rejects_other_layouts(self):
        with self.assertRaises(ValueError):
            TwoSliderConfig(host=0)
        with self.assertRaises(ValueError):
            TwoSliderConfig(rail_start=0.5, rail_end=0.5)


class Policies(unittest.TestCase):
    def run_spin(self, links, seconds=40):
        sim = TwoSliderPendulum(TwoSliderConfig(), theta=[0.05, -0.05])  # not dead upright
        spins = {i: Spin(i) for i in links}
        rated, dt = sim.config.actuator.rated_voltage, 2e-3
        hold = sim.balance_points()
        speeds = []
        for k in range(int(seconds / dt)):
            targets = [spins[i].target(sim) if i in spins else hold[i] for i in (0, 1)]
            sim.step(servo_voltage(targets[1], sim.s, rated),
                     servo_voltage(targets[0], sim.s1, rated), dt)
            if k * dt > seconds / 2:
                speeds.append(sim.omega.copy())
        return sim, np.abs(np.mean(speeds, axis=0))

    def test_spin_turns_each_link_from_rest(self):
        for links in ((0,), (1,), (0, 1)):
            sim, mean = self.run_spin(links)
            for i in links:
                self.assertGreater(mean[i], 0.8, f"link {i + 1} of {links}")
                self.assertLess(mean[i], 3.0)
            self.assertEqual(sim.knocks + sim.rail_knocks, 0)


if __name__ == "__main__":
    unittest.main()
