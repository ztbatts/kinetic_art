"""Two-slider pendulum: link 2's pin slides along link 1, and a slug slides along link 2.

No pin is driven. Link 1 turns on the base pin (joint 1). A block rides a rail on
link 1 and carries the pin that link 2 turns on (joint 2), so a motor can move link
2's pivot along link 1. The slug rides link 2 as in slider.py.

In the zero configuration the block sits on joint 1 and the slug on joint 2, and
both links are balanced there by equal weights in their ends. Moving the block
makes link 1 heavy on one side; moving the slug does the same to link 2.

Coordinates q = (theta_1, theta_2, s, s1):
* s   slug along link 2, from joint 2 (as in slider.py)
* s1  joint 2 along link 1, from joint 1 (signed, metres)

Bodies: link 1, link 2, the slug, the block. Conventions follow slider.py.
"""

from dataclasses import dataclass, field

import numpy as np

from physics import Link
from slider import Actuator, SlidingConfig, SlidingPendulum, Slug

BLOCK_LENGTH = 0.03  # m of rail the block covers


@dataclass
class TwoSliderConfig(SlidingConfig):
    links: list = field(default_factory=lambda: [
        Link(0.40, 0.5, 0.5, 0.04, 0.04), Link(0.30, 0.5, 0.5, 0.02, 0.02)])
    slug: Slug = field(default_factory=lambda: Slug(0.060, 0.2, 0.8))
    block_mass: float = 0.030  # kg: the block, joint 2's bearing and the rail motor
    rail_start: float = 0.2  # ends of the block's rail, as fractions of link 1
    rail_end: float = 0.8
    rail_actuator: Actuator = field(default_factory=Actuator)
    rail_friction: float = 0.2  # N*s/m between block and rail

    def __post_init__(self):
        if isinstance(self.rail_actuator, dict):  # from JSON
            self.rail_actuator = Actuator(**self.rail_actuator)
        super().__post_init__()

    def validate(self):
        super().validate()
        if len(self.links) != 2 or self.host != 1:
            raise ValueError("the two-slider design has two links, with the slug on link 2")
        if self.block_mass < 0 or self.rail_friction < 0:
            raise ValueError("block mass and rail friction cannot be negative")
        if not 0 <= self.rail_start < self.rail_end <= 1:
            raise ValueError("rail ends must be in order, between 0 and 1")
        lo, hi = self.rail_limits()
        if hi - lo < 1e-3:
            raise ValueError("the rail is too short for the block")
        self.rail_actuator.validate()

    def rail_limits(self):
        """Range of joint 2, measured along link 1 from joint 1."""
        link = self.links[0]
        pin = link.parent_pin * link.length
        return (self.rail_start * link.length + BLOCK_LENGTH / 2 - pin,
                self.rail_end * link.length - BLOCK_LENGTH / 2 - pin)


class TwoSliderPendulum(SlidingPendulum):
    def __init__(self, config, theta=None, s=None, s1=None):
        self.s1, self.s1dot = None, 0.0
        self.rail_knocks = 0
        super().__init__(config, theta, s)
        self.drawn, self.held = [0.0, 0.0], [False, False]
        self.s1 = 0.0 if s1 is None else s1
        self._set_pose(self._pose())

    def configure(self, config):
        super().configure(config)
        n = self.n
        block = config.block_mass
        self.body_link = np.r_[self.body_link, 0]
        self.body_r = np.r_[self.body_r, 0.0]
        self.body_e = np.r_[self.body_e, 0.0]
        self.body_m = np.r_[self.body_m, block]
        self.body_I = np.r_[self.body_I, block * BLOCK_LENGTH**2 / 6]  # a square block
        self.own = (np.arange(n)[None, :] == self.body_link[:, None]).astype(float)
        self.rides = self.body_link > 0  # bodies carried by the block
        self.rides[-1] = True
        self.carried = self.body_m[self.rides].sum()
        self.rot_inertia = np.bincount(self.body_link, self.body_I, n)
        self.rail_rotor = config.rail_actuator.reflected_mass
        self.rail_lo, self.rail_hi = config.rail_limits()
        self.D = np.pad(self.D, (0, 1))
        self.D[n + 1, n + 1] = config.rail_friction
        self.drives.append((n + 1, config.rail_actuator))
        if self.s1 is not None:
            self._set_pose(self._pose())

    @property
    def rail_energy(self):
        """J drawn by the rail motor."""
        return self.drawn[1]

    @property
    def rail_stuck(self):
        return self.held[1]

    # --- dynamics -----------------------------------------------------------

    def _pose(self):
        return np.array([*self.theta, self.s, self.s1])

    def _speeds(self):
        return np.array([*self.omega, self.sdot, self.s1dot])

    def _set_pose(self, q):
        super()._set_pose(q)
        self.s1 = float(np.clip(q[-1], self.rail_lo, self.rail_hi))
        self.to_child[0] = self.s1  # joints() and air drag read this

    def _set_speeds(self, v):
        super()._set_speeds(v)
        self.s1dot = float(v[-1])

    def _terms_at(self, q, v):
        n = self.n
        return self.terms(q[:n], q[n], v[:n], v[n], q[n + 1], v[n + 1])

    def _levers(self, s, s1=None):
        s1 = self.s1 if s1 is None else s1
        r = self.body_r.copy()
        r[self.n], r[self.n + 1] = s, s1
        A = self.own * r[:, None]
        A[:self.n + 1, 0] += self.rides[:self.n + 1] * s1  # link 2 and the slug hang from joint 2
        return A, self.own * self.body_e[:, None]

    def _kinematics(self, theta, s, omega, sdot, s1, s1dot):
        n, rides = self.n, self.rides
        sin, cos = np.sin(theta), np.cos(theta)
        A, E = self._levers(s, s1)
        Jx = np.zeros((n + 2, n + 2))
        Jy = np.zeros((n + 2, n + 2))
        Jx[:, :n] = -A * cos + E * sin
        Jy[:, :n] = -A * sin - E * cos
        Jx[n, n], Jy[n, n] = -sin[1], cos[1]
        Jx[rides, n + 1], Jy[rides, n + 1] = -sin[0], cos[0]
        w2 = omega**2
        bx = (A * w2) @ sin + (E * w2) @ cos
        by = -(A * w2) @ cos + (E * w2) @ sin
        c = 2 * sdot * omega[1]  # Coriolis on the slug
        bx[n] -= c * cos[1]
        by[n] -= c * sin[1]
        c = 2 * s1dot * omega[0]  # and on everything the block carries
        bx[rides] -= c * cos[0]
        by[rides] -= c * sin[0]
        return Jx, Jy, bx, by

    def terms(self, theta, s, omega, sdot, s1=None, s1dot=None):
        """Mass matrix and the generalized force from gravity and inertia."""
        s1 = self.s1 if s1 is None else s1
        s1dot = self.s1dot if s1dot is None else s1dot
        n, m = self.n, self.body_m
        Jx, Jy, bx, by = self._kinematics(theta, s, omega, sdot, s1, s1dot)
        M = (Jx.T * m) @ Jx + (Jy.T * m) @ Jy
        M[self.diag, self.diag] += self.rot_inertia
        M[n, n] += self.rotor_mass
        M[n + 1, n + 1] += self.rail_rotor
        Q = Jx.T @ (-m * bx) + Jy.T @ (-m * (self.gravity + by))
        return M, Q

    def step(self, voltage, rail_voltage=None, dt=1e-3):
        """Advance by dt. A voltage of None leaves that motor open circuit."""
        self._advance((voltage, rail_voltage), dt)

    def _end_stops(self):
        super()._end_stops()
        for limit, side in ((self.rail_lo, -1), (self.rail_hi, 1)):
            if side * (self.s1 - limit) >= 0:
                self.s1 = limit
                self.to_child[0] = limit
                if side * self.s1dot > 0:
                    self.rail_knocks += abs(self.s1dot) > 0.01
                    self._stop_dead(self.n + 1)

    # --- readouts -----------------------------------------------------------

    def energy_above_rest(self):
        v = self._speeds()
        rotors = self.rotor_mass * self.sdot**2 + self.rail_rotor * self.s1dot**2
        depth = self.gravity * np.hypot(*self.gravity_moments()).sum()
        return 0.5 * (v @ self.mass_matrix() @ v - rotors) + self.potential() + depth

    def hang(self):
        super().hang()
        self.s1dot = 0.0

    def rail_pull(self):
        """Force (N) with which the swing tugs the block toward +s1 if it is held still."""
        return self._load(self.n + 1)[0]

    def rail_force(self, voltage):
        a = self.config.rail_actuator
        return a.k * a.current(voltage, self.s1dot)

    def balance_points(self):
        """(s1, s) at which link 1 and link 2 are balanced."""
        A = self._levers(0.0, 0.0)[0]
        return (-(self.body_m @ A[:, 0]) / self.carried,
                -(self.body_m @ A[:, 1]) / self.body_m[self.n])


class Spin:
    """Keeps a balanced link turning by holding its sliding weight on the falling side.

    `link` 0 moves the block along link 1; `link` 1 moves the slug along link 2.
    The weight follows reach * sin(angle), throttled as the link nears `rate`.
    """

    def __init__(self, link, rate=2.0, reach=0.02, lead=0.1):
        self.link, self.rate, self.reach, self.lead = link, rate, reach, lead
        self.label = f"auto spin link {link + 1}"

    def target(self, sim, dt=None):
        i = self.link
        centre = sim.balance_points()[i]
        lo, hi = (sim.rail_lo, sim.rail_hi) if i == 0 else (sim.lo, sim.hi)
        reach = min(self.reach, hi - centre, centre - lo)
        angle, speed = sim.theta[i], sim.omega[i]
        if abs(speed) < 0.05 and abs(np.sin(angle)) < 0.2:
            off = reach * np.sign(np.cos(angle))  # at rest: go top-heavy, so it falls
        else:
            gain = np.clip((self.rate - abs(speed)) / self.rate, -1, 1)
            off = reach * gain * np.sign(speed) * np.sin(angle + self.lead * speed)
        return float(centre + off)
