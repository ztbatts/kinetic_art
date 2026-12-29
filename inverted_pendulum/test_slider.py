"""Checks for the sliding-mass pendulum. Run: python -m unittest test_slider"""

import os
import tempfile
import unittest

import numpy as np

from physics import GRAVITY, Link
from slider import DRIVES, Actuator, Pump, SlidingConfig, SlidingPendulum, Slug, servo_voltage


def three_links(offset=0.004):
    return SlidingConfig(
        [Link(0.35, 0.10, 0.90, tail_weight=0.01), Link(0.30, 0.40, 0.85),
         Link(0.20, 0.30, 1.0, head_weight=0.02)],
        host=1, slug=Slug(0.05, 0.1, 0.9, offset=offset), actuator=DRIVES["Ideal"],
        joint_friction=0.0, track_friction=0.0, drag_coefficient=0.0)


def lagrangian(sim, q, v):
    """Kinetic minus potential energy from plain geometry, independent of sim.terms."""
    n, host, slug = sim.n, sim.host, sim.config.slug
    def place(q):
        th = q[:n]
        u = np.stack([-np.sin(th), np.cos(th)], 1)
        left = np.stack([-np.cos(th), -np.sin(th)], 1)
        pins = np.vstack([np.zeros(2, q.dtype), np.cumsum(sim.to_child[:, None] * u, 0)[:-1]])
        centres = [pins[i] + sim.to_com[i] * u[i] for i in range(n)]
        centres.append(pins[host] + q[n] * u[host] + slug.offset * left[host])
        return np.array(centres)

    centres = place(q)
    velocity = place(q + 1e-30j * v).imag / 1e-30  # complex step: exact derivative
    masses = sim.body_m
    spin = np.r_[v[:n], v[host]]
    kinetic = 0.5 * (masses @ (velocity**2).sum(1) + sim.body_I @ spin**2)
    return kinetic - GRAVITY * masses @ centres[:, 1].real


def euler_lagrange_accel(sim, q, v, h=1e-4):
    """Solve d/dt dL/dv = dL/dq for the acceleration by finite differences."""
    m = len(q)
    eye = np.eye(m)

    def dL_dv(q, v):
        return np.array([(lagrangian(sim, q, v + h * e) - lagrangian(sim, q, v - h * e)) / (2 * h)
                         for e in eye])

    M = np.array([(dL_dv(q, v + h * e) - dL_dv(q, v - h * e)) / (2 * h) for e in eye]).T
    mixed = np.array([(dL_dv(q + h * e, v) - dL_dv(q - h * e, v)) / (2 * h) for e in eye]).T
    dL_dq = np.array([(lagrangian(sim, q + h * e, v) - lagrangian(sim, q - h * e, v)) / (2 * h)
                      for e in eye])
    return np.linalg.solve(M, dL_dq - mixed @ v), M


class Dynamics(unittest.TestCase):
    def test_matches_euler_lagrange(self):
        for offset in (0.0, 0.004, 0.03):
            sim = SlidingPendulum(three_links(offset))
            q = np.array([2.1, -0.7, 0.9, 0.05])
            v = np.array([1.3, -2.0, 0.6, 0.4])
            ours = sim._accel(q, v)
            sim.theta, sim.s, sim.omega, sim.sdot = q[:3], q[3], v[:3], v[3]
            theirs, M = euler_lagrange_accel(sim, q, v)
            np.testing.assert_allclose(sim.mass_matrix(), M, rtol=1e-5, atol=1e-9)
            np.testing.assert_allclose(ours, theirs, rtol=1e-4, atol=1e-6)

    def test_energy_conserved_with_free_slug(self):
        config = three_links()
        config.slug = Slug(0.05, 0.0, 1.0, offset=0.004)
        sim = SlidingPendulum(config, theta=[2.0, 1.0, -0.5], s=0.0)
        sim.sdot = 0.05
        start = end = sim.energy()
        for steps in range(1500):
            sim.step(None)
            if sim.knocks:  # stop before the knock at the end of the track
                break
            end = sim.energy()
        self.assertGreater(steps, 200)  # long enough to mean something
        self.assertAlmostEqual(end, start, delta=1e-6 + 1e-6 * abs(start))

    def test_knock_only_loses_energy(self):
        config = three_links()
        sim = SlidingPendulum(config, theta=[2.5, 2.0, 1.0])
        for _ in range(3000):
            before = sim.energy()
            sim.step(None)
            self.assertLessEqual(sim.energy(), before + 1e-6)
        self.assertGreater(sim.knocks, 0)
        self.assertTrue(sim.lo <= sim.s <= sim.hi)

    def test_friction_only_removes_energy(self):
        config = three_links()
        config.joint_friction, config.track_friction, config.drag_coefficient = 1e-4, 0.3, 1.5
        sim = SlidingPendulum(config, theta=[2.0, 1.0, -0.5])
        last = sim.energy()
        for _ in range(2000):
            sim.step(None)
            self.assertLessEqual(sim.energy(), last + 1e-6)
            last = sim.energy()

    def test_hang_is_at_rest(self):
        sim = SlidingPendulum(three_links(0.03), s=0.08)
        sim.hang()
        _, force = sim.terms(sim.theta, sim.s, np.zeros(3), 0.0)
        np.testing.assert_allclose(force[:3], 0, atol=1e-12)  # no torque on any pin
        self.assertAlmostEqual(sim.energy_above_rest(), 0, places=9)

    def test_small_swing_period(self):
        """One link with the slug held: the readout matches the simulated period."""
        config = SlidingConfig([Link(0.3, 0.1, 0.9)], host=0, slug=Slug(0.04, 0.5, 0.95),
                               joint_friction=0, track_friction=0, drag_coefficient=0)
        sim = SlidingPendulum(config, s=0.15)
        sim.hang()
        sim.theta += 0.02
        crossings, t, last = [], 0.0, sim.theta[0] - np.pi
        while len(crossings) < 3:
            sim.step(servo_voltage(0.15, sim.s, 6.0))
            t += 1e-3
            now = sim.theta[0] - np.pi
            if last < 0 <= now:
                crossings.append(t)
            last = now
        self.assertAlmostEqual(crossings[2] - crossings[1], sim.periods()[0], delta=0.01)


class Actuation(unittest.TestCase):
    def test_slug_reaches_no_load_speed(self):
        """Host link lying flat on a balanced single link: no gravity along the track."""
        config = SlidingConfig([Link(0.4, 0.5, 0.9)], host=0, slug=Slug(0.03, 0.0, 1.0),
                               actuator=DRIVES["Ideal"],
                               joint_friction=0, track_friction=0, drag_coefficient=0)
        sim = SlidingPendulum(config, theta=[np.pi / 2])
        sim.s = sim.lo
        for _ in range(60):
            sim.step(6.0)
            sim.theta[:] = np.pi / 2  # hold the link still
            sim.omega[:] = 0
        self.assertAlmostEqual(sim.sdot, config.actuator.max_speed, delta=0.01)

    def test_servo_holds_position(self):
        sim = SlidingPendulum(three_links(), theta=[2.0, 1.0, -0.5])
        target = 0.02
        for _ in range(4000):
            sim.step(servo_voltage(target, sim.s, 6.0))
        self.assertAlmostEqual(sim.s, target, delta=0.003)

    def test_pump_raises_energy_and_then_holds(self):
        config = SlidingConfig(actuator=DRIVES["Ideal"], drag_coefficient=1.5)
        config.pump_energy = 0.08
        sim = SlidingPendulum(config)
        sim.hang()
        sim.theta[0] += 0.1  # a small push to start from
        pump = Pump()
        start = sim.energy_above_rest()
        hold = sim.s
        peak = 0.0
        for _ in range(60000):
            target = pump.target(sim, 1e-3)
            if target is not None:
                hold = target
            sim.step(servo_voltage(hold, sim.s, config.actuator.rated_voltage))
            peak = max(peak, sim.energy_above_rest())
        self.assertGreater(peak, 10 * start)
        self.assertLess(peak, 2 * config.pump_energy)

    def test_supply_energy_covers_work(self):
        """Energy drawn >= mechanical energy gained (the rest heats the winding)."""
        config = three_links()
        sim = SlidingPendulum(config)
        sim.hang()
        start = sim.energy()
        for i in range(3000):
            sim.step(6.0 if (i // 300) % 2 == 0 else -6.0)
        self.assertGreater(sim.supply_energy, sim.energy() - start)


def swinging(drive, steps=3000, voltage=None):
    """A tilted, swinging pendulum with the slug's motor at `voltage`."""
    config = SlidingConfig(actuator=drive, joint_friction=0, drag_coefficient=0)
    sim = SlidingPendulum(config, theta=[2.2, 1.0])
    start, energies = sim.s, [sim.energy()]
    for _ in range(steps):
        sim.step(voltage, 2e-3)
        energies.append(sim.energy())
    return sim, start, np.array(energies)


class Transmission(unittest.TestCase):
    def test_reflected_inertia(self):
        a = DRIVES["Rack 30:1"]
        r = 0.0251 / (2 * np.pi)
        self.assertAlmostEqual(a.reflected_mass, 1.5e-8 * 900 / r**2, places=9)
        self.assertAlmostEqual(a.max_speed, 1000 / 60 * 0.0251, places=9)

    def test_self_locking_screw_holds_without_power(self):
        sim, start, _ = swinging(DRIVES["Screw 0.5 mm"])
        self.assertAlmostEqual(sim.s, start, delta=1e-5)  # creeps < 10 um from splitting
        self.assertTrue(sim.stuck)

    def test_backdrivable_rack_slides_without_power(self):
        drive = DRIVES["Rack 30:1"]
        sim, start, energies = swinging(drive)
        self.assertGreater(abs(sim.s - start), 0.01)
        self.assertTrue(np.all(np.diff(energies) <= 1e-6))  # friction only takes energy

    def test_powered_screw_reaches_its_speed(self):
        """Hanging link, slug driven downward: motor, weight and friction balance."""
        drive = DRIVES["Screw 8 mm"]
        slug = Slug(0.03, 0.0, 1.0)
        config = SlidingConfig([Link(0.4, 0.5, 0.9)], host=0, slug=slug,
                               actuator=drive, track_friction=0, drag_coefficient=0)
        sim = SlidingPendulum(config, theta=[np.pi])  # hanging, +s points down
        sim.s = sim.lo
        for _ in range(250):
            sim.step(6.0, 1e-3)
        self.assertAlmostEqual(sim.theta[0], np.pi, delta=1e-6)  # pulls through the pin
        # eta*F + eta_back*weight = preload, with F = k(V - k v)/R
        weight = slug.mass * GRAVITY
        force = (drive.preload_friction - drive.backdrive_efficiency * weight) / drive.efficiency
        expected = (6.0 - force * drive.resistance / drive.k) / drive.k
        self.assertAlmostEqual(sim.sdot, expected, delta=0.002)

    def test_old_ideal_actuator_files_load(self):
        config = SlidingConfig()
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "c.json")
            config.save(path)
            import json
            data = json.load(open(path))
            data["actuator"] = {"stall_force": 3.0, "max_speed": 0.4, "rated_voltage": 6.0}
            json.dump(data, open(path, "w"))
            loaded = SlidingConfig.load(path).actuator
        self.assertAlmostEqual(loaded.stall_force, 3.0)
        self.assertAlmostEqual(loaded.max_speed, 0.4)
        self.assertEqual(loaded.reflected_mass, 0.0)


class Config(unittest.TestCase):
    def test_round_trip(self):
        config = three_links()
        config.actuator = Actuator(5, 0.2, 12)
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "c.json")
            config.save(path)
            self.assertEqual(SlidingConfig.load(path), config)

    def test_rejects_slug_longer_than_track(self):
        with self.assertRaises(ValueError):
            SlidingConfig(slug=Slug(0.3, 0.4, 0.6))

    def test_channel_removes_wood(self):
        inside = SlidingPendulum(SlidingConfig(slug=Slug(offset=0.0)))
        outside = SlidingPendulum(SlidingConfig(slug=Slug(offset=0.02)))
        self.assertLess(inside.link_mass[1], outside.link_mass[1])


if __name__ == "__main__":
    unittest.main()
