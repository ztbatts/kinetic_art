"""Planar pendulum driven only by a mass that slides along one of its links.

Like a child pumping a swing: no motor turns any pin. A brass slug rides a straight
track on one "host" link (link 2 by default) and an idealized linear actuator pushes
it along. Moving the slug changes the links' inertia and balance, which can feed
energy into the swing or tip a nearly balanced link over.

Topology (a tree): base -pin- link 1 -pin- link 2 -pin- link 3, plus
host link -prismatic- slug.

Conventions follow physics.py
-----------------------------
* SI units, y up, theta counter-clockwise from straight up, all angles absolute.
* Link i points along u = (-sin t, cos t); n = du/dt = (-cos t, -sin t) is its left.
* s is the slug's position along the host link, measured from the host's parent pin
  (signed, metres). Its track can sit `offset` metres to the left of the centre line.

Generalized coordinates q = (theta_1 .. theta_n, s). By Kane's method,

    M(q) q'' = sum_b J_b^T m_b (g - a_b) + friction, drag and actuator forces

where J_b is the Jacobian of body b's centre and a_b is the part of its acceleration
that does not depend on q''. Bodies are each link (with any hidden weights) and the
slug, which also turns with its host link.
"""

from dataclasses import asdict, dataclass, field
import json

import numpy as np

from physics import (
    AIR_DENSITY, GRAVITY, HARDWOOD_DENSITY, LINK_DEPTH, LINK_WIDTH, MAX_LENGTH,
    MIN_LENGTH, WEIGHT_DENSITY, WEIGHT_SECTION, Link,
)

MAX_LINKS = 3
SLUG_WIDTH = LINK_WIDTH - 0.004  # same pocket as the hidden weights
END_MARGIN = 0.004  # m; controllers aim this far short of the end stops


@dataclass
class Slug:
    mass: float = 0.060  # kg of brass
    track_start: float = 0.05  # ends of the track, as fractions of the host link
    track_end: float = 0.95  # from its tail
    offset: float = 0.0  # m, sideways (left) from the link's centre line

    @property
    def length(self):
        return self.mass / (WEIGHT_DENSITY * WEIGHT_SECTION)

    @property
    def inertia(self):
        return self.mass * (self.length**2 + SLUG_WIDTH**2) / 12

    @property
    def hidden(self):
        """A track inside the wood means a channel cut along the link."""
        return abs(self.offset) < LINK_WIDTH / 2


@dataclass
class Actuator:
    """Ideal DC linear actuator (or motor and lead screw) with back-EMF.

    Specified at the slug by its stall force and no-load speed at rated voltage.
    """

    stall_force: float = 3.0  # N
    max_speed: float = 0.40  # m/s
    rated_voltage: float = 6.0

    @property
    def k(self):
        """Force constant (N/A), equal to the back-EMF constant (V*s/m)."""
        return self.rated_voltage / self.max_speed

    @property
    def resistance(self):
        return self.k * self.rated_voltage / self.stall_force

    def current(self, voltage, speed):
        """voltage=None is an open circuit: the slug slides freely."""
        return 0.0 if voltage is None else (voltage - self.k * speed) / self.resistance


@dataclass
class SlidingConfig:
    links: list = field(default_factory=lambda: [
        Link(0.40, 0.04, 0.96), Link(0.30, 0.50, 0.90)])
    host: int = 1  # which link carries the slug (0 = link 1)
    slug: Slug = field(default_factory=Slug)
    actuator: Actuator = field(default_factory=Actuator)
    joint_friction: float = 5e-5  # N*m*s/rad at every pin
    track_friction: float = 0.2  # N*s/m between slug and track
    drag_coefficient: float = 1.5
    pump_energy: float = 0.05  # J above rest; auto pump holds still above this

    def __post_init__(self):
        self.validate()

    def validate(self):
        if not 1 <= len(self.links) <= MAX_LINKS:
            raise ValueError(f"need 1-{MAX_LINKS} links, got {len(self.links)}")
        for link in self.links:
            if not MIN_LENGTH <= link.length <= MAX_LENGTH:
                raise ValueError(f"link length {link.length} m is out of range")
            if min(link.tail_weight, link.head_weight) < 0:
                raise ValueError("weights cannot be negative")
            if not (0 <= link.parent_pin <= 1 and 0 <= link.child_pin <= 1):
                raise ValueError("pin locations must be between 0 and 1")
            tail, head = link.weight_spans()
            if tail[1] > head[0]:
                raise ValueError("hidden weights do not fit")
        if not 0 <= self.host < len(self.links):
            raise ValueError("the slug's host link does not exist")
        slug = self.slug
        if slug.mass <= 0:
            raise ValueError("the slug needs some mass")
        if not 0 <= slug.track_start < slug.track_end <= 1:
            raise ValueError("track ends must be in order, between 0 and 1")
        lo, hi = self.track_limits()
        if hi - lo < 1e-3:
            raise ValueError("the slug is too long for its track")
        a = self.actuator
        if min(a.stall_force, a.max_speed, a.rated_voltage) <= 0:
            raise ValueError("actuator parameters must be positive")
        if min(self.joint_friction, self.track_friction, self.drag_coefficient) < 0:
            raise ValueError("friction and drag cannot be negative")

    def track_limits(self):
        """Range of the slug's centre, measured from the host's parent pin."""
        link, slug = self.links[self.host], self.slug
        pin = link.parent_pin * link.length
        return (slug.track_start * link.length + slug.length / 2 - pin,
                slug.track_end * link.length - slug.length / 2 - pin)

    def save(self, path):
        with open(path, "w") as f:
            json.dump(asdict(self), f, indent=2)

    @classmethod
    def load(cls, path):
        with open(path) as f:
            data = json.load(f)
        data["links"] = [Link(**link) for link in data["links"]]
        data["slug"] = Slug(**data.get("slug", {}))
        data["actuator"] = Actuator(**data.get("actuator", {}))
        return cls(**data)


def host_properties(link, slug):
    """(mass, centre from the tail, inertia) of the host link, minus its channel."""
    mass, com, inertia = link.balance()
    if not slug.hidden:
        return mass, com, inertia
    a, b = slug.track_start * link.length, slug.track_end * link.length
    cut = -HARDWOOD_DENSITY * WEIGHT_SECTION * (b - a)  # wood removed
    parts = [(mass, com, inertia), (cut, (a + b) / 2, cut * ((b - a) ** 2 + SLUG_WIDTH**2) / 12)]
    total = mass + cut
    centre = (mass * com + cut * (a + b) / 2) / total
    return total, centre, sum(i + m * (at - centre) ** 2 for m, at, i in parts)


class SlidingPendulum:
    def __init__(self, config, theta=None, s=None):
        n = len(config.links)
        self.theta = np.zeros(n) if theta is None else np.array(theta, float)
        self.omega = np.zeros(n)
        self.s, self.sdot = None, 0.0
        self.supply_energy = 0.0  # J drawn by the actuator
        self.knocks = 0  # times the slug hit an end of its track
        self.configure(config)
        self.s = float(np.clip((self.lo + self.hi) / 2 if s is None else s, self.lo, self.hi))

    def configure(self, config):
        """Precompute constants. Call again after changing config (same link count)."""
        config.validate()
        self.config = config
        links, n, host = config.links, len(config.links), config.host
        self.n, self.host = n, host
        props = [host_properties(l, config.slug) if i == host else l.balance()
                 for i, l in enumerate(links)]
        mass, com, inertia = np.array(props).T
        length = np.array([l.length for l in links])
        parent = np.array([l.parent_pin for l in links])
        child = np.array([l.child_pin for l in links])
        self.link_mass = mass
        self.to_com = com - parent * length
        self.to_child = (child - parent) * length

        # Bodies: each link, then the slug. r is along the link from its parent pin
        # (the slug's is s, filled in on use), e is sideways.
        slug = config.slug
        self.body_link = np.r_[np.arange(n), host]
        self.body_r = np.r_[self.to_com, 0.0]
        self.body_e = np.r_[np.zeros(n), slug.offset]
        self.body_m = np.r_[mass, slug.mass]
        self.body_I = np.r_[inertia, slug.inertia]
        j = np.arange(n)[None, :]
        self.inboard = (j < self.body_link[:, None]) * self.to_child  # lever on earlier links
        self.own = (j == self.body_link[:, None]).astype(float)
        self.rot_inertia = np.bincount(self.body_link, self.body_I, n)
        self.diag = np.arange(n)

        self.lo, self.hi = config.track_limits()
        if self.s is not None:
            self.s = float(np.clip(self.s, self.lo, self.hi))

        x, w = np.polynomial.legendre.leggauss(6)
        self.drag_at = ((x + 1) / 2 - parent[:, None]) * length[:, None]
        self.drag_factor = (0.5 * AIR_DENSITY * config.drag_coefficient * LINK_DEPTH
                            * length[:, None] * w / 2)

        E = np.eye(n) - np.eye(n, k=-1)
        self.D = np.zeros((n + 1, n + 1))
        self.D[:n, :n] = config.joint_friction * E.T @ E
        self.D[n, n] = config.track_friction

    # --- dynamics -----------------------------------------------------------

    def _levers(self, s):
        """(along, sideways): each body's lever arm on each link angle."""
        r = self.body_r.copy()
        r[-1] = s
        return self.inboard + self.own * r[:, None], self.own * self.body_e[:, None]

    def terms(self, theta, s, omega, sdot):
        """Mass matrix and the generalized force from gravity and inertia."""
        n, host = self.n, self.host
        sin, cos = np.sin(theta), np.cos(theta)
        A, E = self._levers(s)
        # Jacobian of each body's centre, x and y rows: dx/dq, dy/dq.
        Jx = np.empty((n + 1, n + 1))
        Jy = np.empty((n + 1, n + 1))
        Jx[:, :n] = -A * cos + E * sin
        Jy[:, :n] = -A * sin - E * cos
        Jx[:, n] = Jy[:, n] = 0.0
        Jx[n, n], Jy[n, n] = -sin[host], cos[host]
        w2 = omega**2
        bx = (A * w2) @ sin + (E * w2) @ cos
        by = -(A * w2) @ cos + (E * w2) @ sin
        c = 2 * sdot * omega[host]  # Coriolis on the slug
        bx[n] -= c * cos[host]
        by[n] -= c * sin[host]
        m = self.body_m
        M = (Jx.T * m) @ Jx + (Jy.T * m) @ Jy
        M[self.diag, self.diag] += self.rot_inertia
        Q = Jx.T @ (-m * bx) + Jy.T @ (-m * (GRAVITY + by))
        return M, Q

    def mass_matrix(self):
        return self.terms(self.theta, self.s, self.omega, self.sdot)[0]

    def _accel(self, q, v):
        M, Q = self.terms(q[:-1], q[-1], v[:-1], v[-1])
        return np.linalg.solve(M, Q)

    def air_drag(self):
        """Torque on each link angle from quasi-steady drag normal to each link."""
        normal = np.stack([-np.cos(self.theta), -np.sin(self.theta)], axis=1)
        pin_velocity = np.cumsum((self.to_child * self.omega)[:, None] * normal, axis=0)
        pin_velocity = np.vstack([np.zeros(2), pin_velocity[:-1]])
        speed = (pin_velocity * normal).sum(1)[:, None] + self.drag_at * self.omega[:, None]
        force = -self.drag_factor * np.abs(speed) * speed
        total = force.sum(1)[:, None] * normal
        beyond = total.sum(0) - np.cumsum(total, axis=0)
        return (force * self.drag_at).sum(1) + self.to_child * (beyond * normal).sum(1)

    def _drive_and_damp(self, voltage, dt):
        """Exactly integrate M dv/dt = f - D v with the pose held fixed.

        Back-EMF on a light slug is very stiff, so it is not left to RK4.
        """
        n, D = self.n, self.D
        f = np.r_[self.air_drag(), 0.0]
        a = self.config.actuator
        if voltage is not None:
            D = D.copy()
            D[n, n] += a.k**2 / a.resistance
            f[n] += a.k * voltage / a.resistance
        v = np.r_[self.omega, self.sdot]
        L_inv = np.linalg.inv(np.linalg.cholesky(self.mass_matrix()))
        rate, P = np.linalg.eigh(L_inv @ D @ L_inv.T)
        rate = np.maximum(rate, 1e-12)
        z = P.T @ np.linalg.solve(L_inv.T, v)
        g = P.T @ (L_inv @ f)
        z = z * np.exp(-rate * dt) - g * np.expm1(-rate * dt) / rate
        v_new = L_inv.T @ (P @ z)
        if voltage is not None:
            mean_speed = (self.sdot + v_new[n]) / 2
            self.supply_energy += voltage * a.current(voltage, mean_speed) * dt
        self.omega, self.sdot = v_new[:n], float(v_new[n])

    def step(self, voltage, dt=1e-3):
        """Advance by dt. voltage=None leaves the actuator open circuit."""
        self._drive_and_damp(voltage, dt / 2)
        q, v = np.r_[self.theta, self.s], np.r_[self.omega, self.sdot]
        a1 = self._accel(q, v)
        a2 = self._accel(q + dt / 2 * v, v + dt / 2 * a1)
        a3 = self._accel(q + dt / 2 * (v + dt / 2 * a1), v + dt / 2 * a2)
        a4 = self._accel(q + dt * (v + dt / 2 * a2), v + dt * a3)
        q = q + dt * v + dt**2 / 6 * (a1 + a2 + a3)
        v = v + dt / 6 * (a1 + 2 * a2 + 2 * a3 + a4)
        self.theta, self.s, self.omega, self.sdot = q[:-1], float(q[-1]), v[:-1], float(v[-1])
        self._drive_and_damp(voltage, dt / 2)
        self._end_stops()

    def _end_stops(self):
        """The slug stops dead at either end of its track (an inelastic knock)."""
        n = self.n
        for limit, side in ((self.lo, -1), (self.hi, 1)):
            if side * (self.s - limit) >= 0:
                self.s = limit
                if side * self.sdot > 0:
                    response = np.linalg.solve(self.mass_matrix(), np.eye(n + 1)[n])
                    v = np.r_[self.omega, self.sdot] - response * self.sdot / response[n]
                    self.knocks += abs(self.sdot) > 0.01  # not just resting contact
                    self.omega, self.sdot = v[:n], 0.0

    # --- readouts -----------------------------------------------------------

    def joints(self):
        """(n, 2) positions of each link's parent pin; the base is the origin."""
        u = np.stack([-np.sin(self.theta), np.cos(self.theta)], axis=1)
        steps = self.to_child[:, None] * u
        return np.vstack([np.zeros(2), np.cumsum(steps, axis=0)[:-1]])

    def slug_centre(self):
        th = self.theta[self.host]
        u, left = np.array([-np.sin(th), np.cos(th)]), np.array([-np.cos(th), -np.sin(th)])
        return self.joints()[self.host] + self.s * u + self.config.slug.offset * left

    def gravity_moments(self, s=None):
        """(along, sideways) first mass moment of each link, carrying all outboard mass."""
        A, E = self._levers(self.s if s is None else s)
        return self.body_m @ A, self.body_m @ E

    def periods(self, s=None):
        """Each link's small-swing period (s) with the others held still."""
        A, E = self._levers(self.s if s is None else s)
        H = self.body_m @ (A**2 + E**2) + self.rot_inertia
        G = np.hypot(*self.gravity_moments(s))
        with np.errstate(divide="ignore"):
            return 2 * np.pi * np.sqrt(H / (GRAVITY * G))

    def potential(self):
        along, side = self.gravity_moments()
        return GRAVITY * (along @ np.cos(self.theta) - side @ np.sin(self.theta))

    def energy(self):
        v = np.r_[self.omega, self.sdot]
        return 0.5 * v @ self.mass_matrix() @ v + self.potential()

    def energy_above_rest(self):
        """Energy above hanging still with the slug where it is now."""
        return self.energy() + GRAVITY * np.hypot(*self.gravity_moments()).sum()

    def hang(self):
        """Settle at rest in the lowest position, the slug where it is."""
        along, side = self.gravity_moments()
        self.theta = np.pi - np.arctan2(side, along)
        self.omega = np.zeros(self.n)
        self.sdot = 0.0

    def slug_pull(self):
        """Force (N) with which the swing tugs the slug toward +s if it is held still.

        Centrifugal force and gravity along the track, coupled through the links.
        """
        M, Q = self.terms(self.theta, self.s, self.omega, self.sdot)
        free = np.linalg.solve(M, Q)
        response = np.linalg.solve(M, np.eye(self.n + 1)[self.n])
        return free[-1] / response[-1]

    def actuator_force(self, voltage):
        a = self.config.actuator
        return a.k * a.current(voltage, self.sdot)


def servo_voltage(target, s, rated_voltage, band=0.005):
    """Voltage that drives the slug toward target, saturating `band` metres away."""
    return rated_voltage * float(np.clip((target - s) / band, -1, 1))


class Pump:
    """Pump the swing like a child: pull the slug in while the swing tugs on it
    hard, let it out while the tug is weak.

    The work done on the swing over a cycle is -(loop integral of pull ds), so
    moving against the tug when it is above average, and with it when below, feeds
    energy in at both the swing's own frequency (gravity along the track) and
    twice it (centrifugal tug).
    """

    def __init__(self, smoothing=1.0, hysteresis=0.1):
        self.smoothing, self.hysteresis = smoothing, hysteresis
        self.mean = self.spread = None
        self.inward = False

    def target(self, sim, dt):
        """Where the slug should go, or None to hold still (enough energy)."""
        pull = sim.slug_pull()
        if self.mean is None:
            self.mean, self.spread = pull, 0.0
        k = min(dt / self.smoothing, 1.0)
        self.mean += (pull - self.mean) * k
        self.spread += (abs(pull - self.mean) - self.spread) * k
        if sim.energy_above_rest() > sim.config.pump_energy:
            return None
        band = self.hysteresis * self.spread
        if pull > self.mean + band:
            self.inward = True
        elif pull < self.mean - band:
            self.inward = False
        margin = min(END_MARGIN, (sim.hi - sim.lo) / 4)  # brake before the end stops
        return sim.lo + margin if self.inward else sim.hi - margin
