"""Run with `python test_physics.py` (or pytest)."""

import os
import tempfile

import numpy as np

from coil import MU0, CoilDrive, loop_field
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
        p = Pendulum(Config(LINKS[:n], joint_friction=0, drag_coefficient=0), theta=np.linspace(0.5, 2, n))
        e0 = p.energy()
        scale = GRAVITY * np.abs(p.G).sum()
        for _ in range(3000):
            p.step(None)
        assert abs(p.energy() - e0) < 1e-4 * scale, (n, e0, p.energy())


def test_air_drag_of_single_link():
    """Pinned at one end: torque = rho/2 * Cd * depth * omega^2 * L^4 / 4."""
    p = Pendulum(Config([Link(0.4, 0.0)]), omega=[-3.0])
    expected = 0.5 * 1.2 * 1.5 * 0.01 * 9 * 0.4**4 / 4
    assert np.isclose(p.air_drag()[0], expected)


def test_air_drag_power_matches_point_velocities():
    """Generalised torque * speed must equal force * velocity summed along the links."""
    rng = np.random.default_rng(4)
    th, om = rng.uniform(-3, 3, 4), rng.uniform(-5, 5, 4)
    p = Pendulum(Config(LINKS[:4]), th, om)
    power, pin_vel = 0.0, np.zeros(2)
    for link, t, w in zip(LINKS, th, om):
        n = np.array([-np.cos(t), -np.sin(t)])
        s = ((np.arange(4000) + 0.5) / 4000 - link.parent_pin) * link.length
        v = pin_vel @ n + s * w
        power -= 0.5 * 1.2 * 1.5 * 0.01 * (np.abs(v) ** 3).sum() * link.length / 4000
        pin_vel = pin_vel + (link.child_pin - link.parent_pin) * link.length * w * n
    assert np.isclose(p.air_drag() @ om, power, rtol=0.01)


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
    p = Pendulum(Config([link], joint_friction=0, drag_coefficient=0), theta=[np.pi + 0.01])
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
    p = Pendulum(Config([Link(0.3, parent_pin=0.5)], joint_friction=0, drag_coefficient=0))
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


def ring_flux(a, z, points, moments, n=400):
    """Flux of point dipoles through a ring of radius a at height z, as the line
    integral of vector potential. Shares no code or formula with coil.py."""
    t = np.arange(n) * 2 * np.pi / n
    ring = np.stack([a * np.cos(t), a * np.sin(t), np.full(n, z)], -1)
    dl = np.stack([-a * np.sin(t), a * np.cos(t), 0 * t], -1) * 2 * np.pi / n
    r = ring[:, None] - points
    A = MU0 / (4 * np.pi) * np.cross(moments, r) / np.linalg.norm(r, axis=-1)[..., None] ** 3
    return (A.sum(1) * dl).sum()


def test_loop_field_on_axis():
    z = np.array([0.0, 0.01, 0.05])
    _, bz = loop_field(0.02, np.zeros(3), z)
    assert np.allclose(bz, MU0 * 0.02**2 / (2 * (0.02**2 + z**2) ** 1.5), rtol=1e-12)


def test_coil_flux_matches_brute_force():
    """Magnet as a cloud of dipoles, coil as 12 x 12 rings, at awkward 3D poses."""
    c = CoilDrive()
    g = (np.arange(8) + 0.5) / 8
    s, r, t = (v.ravel() for v in np.meshgrid(c.magnet_length * (g - 0.5),
               c.magnet_diameter / 2 * np.sqrt(g), 2 * np.pi * g, indexing="ij"))
    moment = 1.3 / MU0 * np.pi * 0.004**2 * c.magnet_length / len(s)
    for centre, axis in [((0.0, 0, 0.0186), (0, 0, -1.0)), ((0.012, 0, 0.02), (0.1, 0, -1.0)),
                         ((0.02, 0.01, 0.025), (0.5, 0.3, 1.0)), ((0.1, 0, 0.05), (1.0, 0, -0.2))]:
        axis = np.array(axis) / np.linalg.norm(axis)
        e1 = np.cross(axis, [0, 1.0, 0]); e1 /= np.linalg.norm(e1)
        e2 = np.cross(axis, e1)
        pts = (np.array(centre) + s[:, None] * axis + (r * np.cos(t))[:, None] * e1
               + (r * np.sin(t))[:, None] * e2)
        h = (np.arange(12) + 0.5) / 12
        brute = np.mean([ring_flux(a, z, pts, moment * axis)
                         for a in 0.005 + 0.010 * h for z in c.height * (h - 0.5)]) * c.winding_turns
        got = c.flux_linkage(centre, axis)
        assert abs(got - brute) < 0.01 * abs(brute), (centre, got, brute)


def test_coil_inductance_formula():
    """Wheeler's formula against energy stored in the exact field: L = N * mean flux."""
    c = CoilDrive()
    n, total = 24, 0.0
    h = (np.arange(n) + 0.5) / n
    radii = 0.005 + 0.010 * h
    rho = (np.arange(600) + 0.5) * 0.015 / 600
    for z in c.height * (h[: n // 2] - 0.5):
        _, bz = c.field_per_amp(rho, np.full(600, z), order=24)
        through = np.cumsum(bz * 2 * np.pi * rho) * 0.015 / 600
        total += np.interp(radii, rho + 0.015 / 1200, through).sum()
    L = c.winding_turns * total / (n * n / 2)
    assert np.isclose(L, c.coil_inductance, rtol=0.05), (L, c.coil_inductance)


def coil_pendulum(theta=2.0, **kw):
    cfg = Config([Link(0.5, 0.75)], joint_friction=0, drag_coefficient=0, coil=CoilDrive(installed=True, **kw))
    return Pendulum(cfg, theta=[theta])


def test_coil_table_matches_exact_slope():
    p = coil_pendulum()
    phi = np.linspace(0.001, 0.4, 300)
    exact = p.config.coil.slope_at(phi, 0.375, order=8)
    table = np.array([p.circuit.slope(x) for x in phi])
    assert np.abs(table - exact).max() < 0.02 * np.abs(exact).max()
    assert p.circuit.slope(0.02) > 0 > p.circuit.slope(-0.02)  # pushes outward


def test_magnet_mass_matches_point_by_point_sum():
    cfg = Config([Link(0.5, 0.75)], coil=CoilDrive(installed=True))
    p, link, m = Pendulum(cfg), cfg.links[0], cfg.coil.magnet_mass
    arm = -(0.375 - 0.0075)
    assert np.isclose(p.G[0], link.mass * (0.5 - 0.75) * 0.5 + m * arm)
    own = m * (3 * 0.004**2 + 0.015**2) / 12
    assert np.isclose(p.H[0, 0], link.inertia + link.mass * 0.125**2 + m * arm**2 + own)


def test_coil_energy_balance():
    """Supply energy = heat in the copper + work done on the link."""
    p = coil_pendulum(theta=0.9, gap=0.003, max_rpm=1000, diode_drop=0.0)
    start, heat, dt = p.energy(), 0.0, 1e-4
    for _ in range(40000):
        before = p.circuit.current
        p.step(None, dt)
        heat += p.circuit.R * (before**2 + p.circuit.current**2) / 2 * dt
    gained = p.energy() - start
    stored = p.circuit.L * p.circuit.current**2 / 2
    supplied = p.circuit.supply_energy
    assert p.circuit.pushes > 3 and gained > 0
    assert np.isclose(supplied, heat + gained + stored, rtol=0.01), (supplied, heat, gained)


def test_coil_converges_with_time_step():
    ends = []
    for dt in (1e-3, 1e-4):
        p = coil_pendulum(theta=1.2, gap=0.003, max_rpm=1000)
        for _ in range(round(4 / dt)):
            p.step(None, dt)
        ends.append(p.energy())
    assert np.isclose(ends[0], ends[1], rtol=0.02), ends


def test_flyback_diode_drags_only_when_emf_beats_it():
    for drop, loses in ((0.0, True), (50.0, False)):
        p = coil_pendulum(theta=0.9, gap=0.003, diode_drop=drop)
        p.circuit.powered = False
        start = p.energy()
        for _ in range(4000):
            p.step(None)
        assert (p.energy() < start - 1e-5) == loses, (drop, p.energy() - start)
        assert p.circuit.supply_energy == 0


def test_no_push_above_speed_limit():
    p = coil_pendulum(theta=0.9, max_rpm=1)
    for _ in range(4000):
        p.step(None)
    assert p.circuit.pushes == 0


def test_push_then_coast_until_slow():
    p = coil_pendulum(max_rpm=50, resume_rpm=20)
    pushed = []
    for rpm in (10, 40, 60, 40, 30, 15, 40):
        before = p.circuit.pushes
        speed = rpm * 2 * np.pi / 60
        p.circuit.update_switch(-0.01, speed, 1e-3)
        p.circuit.previous_phi = -0.01
        p.circuit.pushes, p.circuit.pulse_left = before, 0.0
        p.circuit.update_switch(0.01, speed, 1e-3)
        pushed.append(p.circuit.pulse_left > 0)
        p.circuit.previous_phi = None
    assert pushed == [True, True, False, False, False, True, True], pushed


def test_hidden_weights_match_sliced_link():
    """Mass, balance and inertia against a link cut into thin slices by hand."""
    link = Link(0.4, 0.56, 0.97, tail_weight=0.06, head_weight=0.02)
    magnet = 0.02
    n = 400000
    x = (np.arange(n) + 0.5) * link.length / n
    tail = (x > 0.02) & (x < 0.02 + 0.06 / (8500 * 0.016 * 0.008))
    head = (x < 0.4 - 0.005) & (x > 0.4 - 0.005 - 0.02 / (8500 * 0.016 * 0.008))
    brass = tail | head
    dx = link.length / n
    wood = 700 * (0.02 * 0.01 - brass * 0.016 * 0.008) * dx
    metal = 8500 * brass * 0.016 * 0.008 * dx
    mass = (wood + metal).sum()
    com = ((wood + metal) * x).sum() / mass
    across = (700 * 0.01 * 0.02**3 / 12 + brass * (8500 - 700) * 0.008 * 0.016**3 / 12) * dx
    inertia = ((wood + metal) * (x - com) ** 2 + across).sum()
    assert np.allclose(link.balance((magnet, 0)), (mass, com, inertia), rtol=1e-4)


def test_weights_that_do_not_fit():
    link = Link(0.10, tail_weight=0.2)
    try:
        Config([link])
        raise AssertionError("accepted a weight longer than its link")
    except ValueError:
        pass
    link.fit_weights()
    Config([link])


def test_periods_and_exchange_time():
    """Link 2 alone, then a matched pair handing over its energy in T / (2 * coupling)."""
    cfg = Config([Link(0.40, 0.5, 0.95), Link(0.45, 0.42)], joint_friction=0, drag_coefficient=0)
    e, L = 0.08 * 0.45, 0.45
    plain = 2 * np.pi * np.sqrt(((L**2 + 0.02**2) / 12 + e**2) / (9.81 * e))
    assert np.isclose(Pendulum(cfg).natural_periods()[1], plain)

    lo, hi = 0.55, 0.95  # slide link 1's pin until the periods match, tail-heavy
    for _ in range(60):
        cfg.links[0].parent_pin = (lo + hi) / 2
        p = Pendulum(cfg)
        slow = p.G[0] > 0 or p.natural_periods()[0] > p.natural_periods()[1]
        lo, hi = ((lo + hi) / 2, hi) if slow else (lo, (lo + hi) / 2)
    period = p.natural_periods()[1]
    p.hang()
    rest = p.theta.copy()
    p.theta[0] += 0.05
    expected = period / (2 * p.couplings()[0])
    steps = int(2 * expected / 1e-3)
    trace = np.empty((steps, 2))
    for i in range(steps):
        p.step(None)
        trace[i] = p.theta - rest
    window = int(period / 1e-3)
    envelope = np.array([np.abs(trace[i:i + window, 0]).max() for i in range(0, steps - window, 20)])
    handover = envelope.argmin() * 0.02 + period / 2
    assert envelope.min() < 0.1 * 0.05, envelope.min()
    assert np.isclose(handover, expected, rtol=0.15), (handover, expected)


def test_coil_starts_from_rest():
    for start_pulse, moves in ((0.15, True), (0.0, False)):
        cfg = Config([Link(0.44, 0.68)], coil=CoilDrive(True, gap=0.003, angle=np.radians(1),
                                                        start_pulse=start_pulse))
        p = Pendulum(cfg)
        p.hang()
        biggest = 0.0
        for _ in range(8000):
            p.step(None)
            biggest = max(biggest, abs(p.theta[0]))
        assert (biggest > 0.1) == moves, (start_pulse, biggest)


def test_old_config_files_still_load():
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, "c.json")
        with open(path, "w") as f:
            f.write('{"links": [{"length": 0.4, "parent_pin": 0.7, "child_pin": 0.9}],'
                    '"motor": {"stall_torque": 0.2, "max_rpm": 50, "rated_voltage": 6}, "joint_friction": 0}')
        assert not Config.load(path).coil.installed


def test_config_round_trip():
    cfg = Config(LINKS[:2], Motor(0.7, 50), 1e-3, coil=CoilDrive(True, gap=0.004, turns=900))
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, "c.json")
        cfg.save(path)
        assert Config.load(path) == cfg


if __name__ == "__main__":
    for name, test in list(globals().items()):
        if name.startswith("test_"):
            test()
            print("ok  ", name)
