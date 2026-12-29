"""Checks for the tilting sliding-mass pendulum. Run: python -m unittest test_tilt"""

from dataclasses import replace
import os
import tempfile
import unittest

import numpy as np

from physics import GRAVITY, LINK_DEPTH, LINK_WIDTH, Link
from slider import DRIVES, SlidingConfig, SlidingPendulum, Slug
from tilt import (
    POCKET_DEPTH, TILT_LIMIT, Frame, TiltConfig, TiltingPendulum, TiltServo, worm_gearmotor,
)

FREE = replace(worm_gearmotor(), rotor_inertia=0.0, efficiency=1.0, backdrive_efficiency=1.0,
               preload_friction=0.0)  # joint 1 turning freely


def config(offset=0.004, tilt_drive=FREE, **kw):
    """Three swinging links on an unbalanced frame, with nothing symmetrical."""
    return TiltConfig(
        [Link(0.35, 0.10, 0.90, tail_weight=0.01), Link(0.30, 0.40, 0.85),
         Link(0.20, 0.30, 1.0, head_weight=0.02)],
        host=1, slug=Slug(0.05, 0.1, 0.9, offset=offset), actuator=DRIVES["Ideal"],
        joint_friction=0.0, track_friction=0.0, drag_coefficient=0.0,
        frame=Frame(0.3, 0.1, 0.012, 0.4, 0.8), tilt_drive=tilt_drive, **kw)


def box_points(centre_along, size, mass):
    """Eight point masses with a box's mass, centre and second moments of mass."""
    corners = np.array(np.meshgrid(*[[-1, 1]] * 3)).reshape(3, -1).T
    return [(mass / 8, *(np.array([centre_along, 0, 0]) + c * np.array(size) / np.sqrt(12)))
            for c in corners]


def particles(cfg):
    """(link, moves with slug, mass, along from tail, left, depth) for every body part,
    from the wood, brass and channel dimensions alone."""
    parts = []
    for i, link in enumerate(cfg.links):
        boxes = [(link.length / 2, link.length, (LINK_WIDTH, LINK_DEPTH), link.mass)]
        pocket = (LINK_WIDTH - 0.004, POCKET_DEPTH)
        for a, b in link.weight_spans():
            boxes.append(((a + b) / 2, b - a, pocket, (8500 - 700) * pocket[0] * pocket[1] * (b - a)))
        if i == cfg.host and cfg.slug.hidden:
            a, b = cfg.slug.track_start * link.length, cfg.slug.track_end * link.length
            boxes.append(((a + b) / 2, b - a, pocket, -700 * pocket[0] * pocket[1] * (b - a)))
        for at, length, section, mass in boxes:
            parts += [(i, 0, *p) for p in box_points(at, (length, *section), mass)]
    slug = cfg.slug
    parts += [(cfg.host, 1, *p) for p in
              box_points(0, (slug.length, LINK_WIDTH - 0.004, POCKET_DEPTH), slug.mass)]
    return np.array(parts)


def lagrangian_3d(cfg, parts, q, v):
    """Kinetic minus potential energy of point masses placed by 3D rotations in the
    world frame (+X into the page, +Y left, +Z up). Shares no equations with tilt.py."""
    n = len(cfg.links)
    frame = cfg.frame
    link = parts[:, 0].astype(int)
    parent = np.array([l.parent_pin * l.length for l in cfg.links])
    reach = np.array([(l.child_pin - l.parent_pin) * l.length for l in cfg.links])

    def place(q):
        th, s, phi = q[:n], q[n], q[n + 1]
        # Up the link and to its left, in world (Y, Z) before tilting.
        u = np.stack([np.sin(th), np.cos(th)], 1)
        left = np.stack([np.cos(th), -np.sin(th)], 1)
        pins = np.vstack([np.zeros((1, 2), q.dtype), np.cumsum(reach[:, None] * u, 0)[:-1]])
        along = parts[:, 3] + np.where(parts[:, 1] == 1, s, -parent[link])
        side = parts[:, 4] + np.where(parts[:, 1] == 1, cfg.slug.offset, 0.0)
        yz = pins[link] + along[:, None] * u[link] + side[:, None] * left[link]
        depth = parts[:, 5] - (frame.thickness / 2 + LINK_DEPTH / 2 + frame.clearance
                               + link * (LINK_DEPTH + frame.clearance))
        flat = np.stack([depth + 0 * q[0], yz[:, 0],
                         yz[:, 1] + (frame.pendulum_pin - frame.axis_pin) * frame.length], 1)
        c, s_ = np.cos(phi), np.sin(phi)
        rot_y = np.array([[c, 0, s_], [0, 1, 0], [-s_, 0, c]])  # right-handed about +Y
        return flat @ rot_y.T

    def frame_points(q):
        c, s_ = np.cos(q[n + 1]), np.sin(q[n + 1])
        board = box_points((0.5 - frame.axis_pin) * frame.length,
                           (frame.length, frame.width, frame.thickness),
                           700 * frame.length * frame.width * frame.thickness)
        return (np.array([p[0] for p in board]),
                np.array([[s_ * z + c * x, y + 0 * c, c * z - s_ * x] for _, z, y, x in board]))

    step = 1e-30j
    total = 0.0
    for masses, where in ((parts[:, 2], place), (frame_points(q)[0], lambda q: frame_points(q)[1])):
        velocity = where(q + step * v).imag / 1e-30
        total += 0.5 * masses @ (velocity**2).sum(1) - GRAVITY * masses @ where(q + 0j)[:, 2].real
    return total


def euler_lagrange(L, q, v, h=1e-4):
    eye = np.eye(len(q))
    dv = lambda q, v: np.array([(L(q, v + h * e) - L(q, v - h * e)) / (2 * h) for e in eye])
    M = np.array([(dv(q, v + h * e) - dv(q, v - h * e)) / (2 * h) for e in eye]).T
    mixed = np.array([(dv(q + h * e, v) - dv(q - h * e, v)) / (2 * h) for e in eye]).T
    dq = np.array([(L(q + h * e, v) - L(q - h * e, v)) / (2 * h) for e in eye])
    return M, np.linalg.solve(M, dq - mixed @ v)


class Dynamics(unittest.TestCase):
    def test_matches_3d_euler_lagrange(self):
        for offset in (0.0, 0.004, 0.03):
            cfg = config(offset)
            sim, parts = TiltingPendulum(cfg), particles(cfg)
            q = np.array([2.1, -0.7, 0.9, 0.05, 0.6])
            v = np.array([1.3, -2.0, 0.6, 0.4, 1.7])
            sim._set_pose(q)
            sim._set_speeds(v)
            M, accel = euler_lagrange(lambda q, v: lagrangian_3d(cfg, parts, q, v), q, v)
            np.testing.assert_allclose(sim.mass_matrix(), M, rtol=1e-5, atol=1e-8)
            np.testing.assert_allclose(sim._accel(q, v), accel, rtol=1e-4, atol=1e-5)
            L = lagrangian_3d(cfg, parts, q, v)
            self.assertAlmostEqual(sim.energy() - 2 * sim.potential(), L, places=9)

    def test_energy_conserved_with_everything_free(self):
        sim = TiltingPendulum(config(), theta=[2.0, 1.0, -0.5], s=0.0, tilt=0.4)
        start = end = sim.energy()
        for steps in range(1500):
            sim.step(None)
            if sim.knocks or abs(sim.tilt) >= TILT_LIMIT:
                break
            end = sim.energy()
        self.assertGreater(steps, 150)
        self.assertGreater(abs(sim.tilt - 0.4), 0.1)  # joint 1 really moved
        self.assertAlmostEqual(end, start, delta=2e-6)

    def test_upright_and_locked_matches_slider(self):
        """At zero tilt with joint 1 locked, this is the earlier simulator."""
        lock = replace(worm_gearmotor(), rotor_inertia=1e3)  # immovable
        cfg = config(tilt_drive=lock)
        flat = SlidingConfig(cfg.links, cfg.host, cfg.slug, cfg.actuator, 0.0, 0.0, 0.0)
        a = TiltingPendulum(cfg, theta=[2.0, 1.0, -0.5], s=0.0)
        b = SlidingPendulum(flat, theta=[2.0, 1.0, -0.5], s=0.0)
        for _ in range(500):
            a.step(3.0, None)
            b.step(3.0)
        np.testing.assert_allclose(a.theta, b.theta, atol=1e-6)
        self.assertAlmostEqual(a.s, b.s, delta=1e-6)


class Tilting(unittest.TestCase):
    def test_tilt_slows_the_swing(self):
        """A small swing at 60 degrees takes sqrt(2) times as long."""
        def period(tilt):
            cfg = TiltConfig([Link(0.3, 0.1, 0.9)], host=0, slug=Slug(0.04, 0.5, 0.95),
                             actuator=DRIVES["Screw 0.5 mm"], joint_friction=0, drag_coefficient=0)
            sim = TiltingPendulum(cfg, s=0.15, tilt=tilt)
            sim.hang()
            sim.theta += 0.02
            crossings, last = [], sim.theta[0] - np.pi
            for i in range(5000):
                sim.step(None)
                now = sim.theta[0] - np.pi
                if last < 0 <= now:
                    crossings.append(i * 1e-3 + 1e-3 * last / (last - now))
                last = now
                if len(crossings) == 2:
                    break
            self.assertAlmostEqual(sim.tilt, tilt, delta=1e-4)  # the worm gear held
            self.assertAlmostEqual(crossings[1] - crossings[0], sim.periods()[0], delta=2e-3)
            return crossings[1] - crossings[0]
        self.assertAlmostEqual(period(np.radians(60)) / period(0.0), np.sqrt(2), delta=1e-3)

    def test_servo_reaches_the_target_slowly_then_rests(self):
        cfg = TiltConfig()
        sim = TiltingPendulum(cfg)
        sim.hang()
        servo, target, fastest = TiltServo(sim), np.radians(60), 0.0
        for _ in range(6000):
            sim.step(0.0, servo.voltage(sim, target, 2e-3), 2e-3)
            fastest = max(fastest, sim.tilt_rate)
        self.assertAlmostEqual(sim.tilt, target, delta=np.radians(1))
        self.assertLess(fastest, 1.5 * cfg.tilt_speed)
        self.assertTrue(servo.resting)
        used, angle = sim.tilt_energy, sim.tilt
        for _ in range(1000):
            sim.step(0.0, servo.voltage(sim, target, 2e-3), 2e-3)
        self.assertEqual(sim.tilt_energy, used)  # holds without power
        self.assertAlmostEqual(sim.tilt, angle, delta=1e-4)

    def test_load_on_joint_1(self):
        """Hanging still, joint 1 carries the weight times its horizontal arm."""
        cfg = TiltConfig()
        sim = TiltingPendulum(cfg, tilt=np.radians(40))
        sim.hang()
        h = 1e-6
        sim.tilt += h
        above = sim.potential()
        sim.tilt -= 2 * h
        below = sim.potential()
        sim.tilt += h
        M, Q = sim._terms_now()
        self.assertAlmostEqual(Q[-1], -(above - below) / (2 * h), places=6)


class Config(unittest.TestCase):
    def test_round_trip_and_slider_files(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "c.json")
            cfg = config()
            cfg.save(path)
            self.assertEqual(TiltConfig.load(path), cfg)
            SlidingConfig().save(path)  # a design from the slider app
            self.assertEqual(TiltConfig.load(path), TiltConfig())

    def test_balanced_frame_only_adds_inertia(self):
        light, heavy = TiltConfig(), TiltConfig(frame=Frame(width=0.30))
        a, b = (TiltingPendulum(c, theta=[2.0, 1.0], tilt=0.5) for c in (light, heavy))
        (Ma, Qa), (Mb, Qb) = a._terms_now(), b._terms_now()
        np.testing.assert_allclose(Qa, Qb, atol=1e-12)
        extra = np.zeros_like(Ma)
        extra[-1, -1] = heavy.frame.inertia - light.frame.inertia
        np.testing.assert_allclose(Mb - Ma, extra, atol=1e-12)


if __name__ == "__main__":
    unittest.main()
