"""Run with `python test_physics.py` (or pytest)."""

import os
import tempfile

import numpy as np

from physics import GRAVITY, Config, Link, Motor, Pendulum, pointing_voltage

LINKS = [Link(0.36, 0.35, 0.9), Link(0.10, 0.1, 0.7), Link(0.28, 0.6, 0.2),
         Link(0.20, 0.0, 1.0), Link(0.04, 0.3, 0.9)]


def lagrangian(config, theta, omega):
    """T - V by walking the chain link by link, independent of physics.py's M and G."""
    pin, pin_vel, total = np.zeros(2), np.zeros(2), 0.0
    for link, th, om in zip(config.links, theta, omega):
        u = np.array([-np.sin(th), np.cos(th)])
        du = om * np.array([-np.cos(th), -np.sin(th)])
        com = (0.5 - link.parent_pin) * link.length
        out = (link.child_pin - link.parent_pin) * link.length
        v = pin_vel + com * du
        total += 0.5 * link.mass * v @ v + 0.5 * link.inertia * om**2
        total -= link.mass * GRAVITY * (pin + com * u)[1]
        pin, pin_vel = pin + out * u, pin_vel + out * du
    return total


def test_equations_of_motion_match_euler_lagrange():
    """d/dt(dL/domega) - dL/dtheta must vanish, using finite differences of L."""
    rng = np.random.default_rng(0)
    h = 1e-4
    for n in range(1, 6):
        cfg = Config(LINKS[:n])
        th, om = rng.uniform(-3, 3, n), rng.uniform(-5, 5, n)
        acc = Pendulum(cfg).conservative_accel(th, om)
        eye = np.eye(n) * h

        def momentum(t, w):
            return np.array([(lagrangian(cfg, t, w + e) - lagrangian(cfg, t, w - e)) / (2 * h)
                             for e in eye])

        dp = (momentum(th + h * om, om + h * acc) - momentum(th - h * om, om - h * acc)) / (2 * h)
        dL = np.array([(lagrangian(cfg, th + e, om) - lagrangian(cfg, th - e, om)) / (2 * h)
                       for e in eye])
        assert np.allclose(dp, dL, atol=1e-6, rtol=1e-5), (n, dp, dL)


def test_energy_conserved_without_friction():
    for n in range(1, 6):
        p = Pendulum(Config(LINKS[:n], joint_friction=0), theta=np.linspace(0.5, 2, n))
        e0 = p.energy()
        scale = GRAVITY * np.abs(p.G).sum()
        for _ in range(3000):
            p.step(None)
        assert abs(p.energy() - e0) < 1e-4 * scale, (n, e0, p.energy())


def test_friction_only_removes_energy():
    p = Pendulum(Config(LINKS[:3]), theta=[0.5, 1, 2])
    energies = [p.energy()]
    for _ in range(2000):
        p.step(None)
        energies.append(p.energy())
    assert np.all(np.diff(energies) < 1e-9)
    assert energies[-1] < energies[0]


def test_small_swing_period():
    link = Link(0.30, parent_pin=0.2)
    d = 0.3 * 0.30
    expected = 2 * np.pi * np.sqrt((link.inertia + link.mass * d**2) / (link.mass * GRAVITY * d))
    p = Pendulum(Config([link], joint_friction=0), theta=[np.pi + 0.01])
    crossings, prev = [], p.theta[0] - np.pi
    for i in range(1, 5000):
        p.step(None)
        x = p.theta[0] - np.pi
        if prev > 0 >= x:
            crossings.append((i - 1 + prev / (prev - x)) * 1e-3)
        prev = x
    assert np.allclose(np.diff(crossings), expected, rtol=1e-4)


def test_motor_curve():
    m = Motor(stall_torque=0.4, max_rpm=90, rated_voltage=6)
    top = 90 * 2 * np.pi / 60
    assert np.isclose(m.k * m.current(6, 0), 0.4)
    assert np.isclose(m.current(6, top), 0)
    assert np.isclose(m.k * m.current(6, top / 2), 0.2)
    assert m.current(0, top) < 0  # shorted: back-EMF brakes
    assert m.current(None, top) == 0  # open: coasts


def test_balanced_link_reaches_no_load_speed():
    p = Pendulum(Config([Link(0.3, parent_pin=0.5)], joint_friction=0))
    for _ in range(3000):
        p.step(6.0)
    assert np.isclose(p.omega[0], p.config.motor.max_rpm * 2 * np.pi / 60, rtol=1e-6)


def test_motor_holds_link_at_statics_angle():
    """Steady state under constant voltage: motor torque equals gravity torque."""
    link = Link(0.5, parent_pin=0.0)
    p = Pendulum(Config([link]), theta=[np.pi])
    for _ in range(5000):
        p.step(1.0)
    torque = p.config.motor.stall_torque / 6
    expected = np.pi + np.arcsin(torque / (link.mass * GRAVITY * 0.25))
    assert np.isclose(p.theta[0], expected, atol=1e-5), (p.theta[0], expected)


def test_stiff_motor_on_tiny_links_is_stable():
    cfg = Config([Link(0.04, 0.5, 0.9)] + [Link(0.04, 0.0, 1.0)] * 4, Motor(2.0, 300))
    p = Pendulum(cfg, theta=[0.1, -0.1, 0.2, 0, 0.1])
    for i in range(3000):
        p.step(6.0 if i % 400 < 200 else -6.0)
        assert np.all(np.abs(p.omega) < 1000)


def test_pointing_voltage_direction():
    assert pointing_voltage(0.2, 0.0, 6) > 0
    assert pointing_voltage(-0.2, 0.0, 6) < 0
    assert pointing_voltage(2.0, 0.0, 6) == 6
    assert pointing_voltage(0.1, 0.1 + 4 * np.pi, 6) < 1e-9
    assert pointing_voltage(np.radians(-170), np.radians(170), 6) > 0  # short way round


def test_config_round_trip():
    cfg = Config(LINKS[:2], Motor(0.7, 50), 1e-3)
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, "c.json")
        cfg.save(path)
        assert Config.load(path) == cfg


if __name__ == "__main__":
    for name, test in list(globals().items()):
        if name.startswith("test_"):
            test()
            print("ok  ", name)
