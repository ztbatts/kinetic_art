"""Sliding-mass pendulum on a tilting frame, which turns gravity up and down.

The whole mechanism of slider.py is mounted on a board (link 1) that a slow
gearmotor turns about a horizontal axis. Leaning the board back by phi leaves only
g cos(phi) in the plane the pendulum swings in, so every period stretches by
1 / sqrt(cos(phi)).

Topology: ground -pin 1- link 1 (frame) -pin 2- link 2 -pin 3- link 3 -prismatic- slug.
In the code `links` holds only the swinging links, so links[0] is link 2.

World axes: +X into the page (away from the viewer), +Y left, +Z up. Joint 1 turns
about +Y and the other pins are along X when phi = 0.

Conventions
-----------
* tilt = phi, right-handed about +Y: positive leans the top away from the viewer.
  phi = 0 is the upright mechanism of slider.py, and 90 degrees lays it flat.
* In the mechanism's plane, x points right (-Y) and y points up the board, as in
  slider.py. Heights y are measured from the tilt axis. d is depth behind the
  board's centre plane, so links in front of it have negative d.
* q = (link angles, slug position, phi).

A point at (x, y, d) moves at (x', y' - d phi', y phi') along the plane's own axes.
That coupling gives everything beyond "less gravity": centrifugal force up and down
the board, Coriolis torque on joint 1, and the links' varying inertia about it.
"""

from dataclasses import dataclass, field

import numpy as np

from physics import GRAVITY, HARDWOOD_DENSITY, LINK_DEPTH, LINK_WIDTH
from slider import SLUG_WIDTH, Actuator, SlidingConfig, SlidingPendulum, servo_voltage

TILT_LIMIT = np.pi / 2  # flat, facing up or down
POCKET_DEPTH = LINK_DEPTH - 0.002  # of the brass, along the links' thickness


@dataclass
class Frame:
    """Link 1: a wooden board, pinned like the other links.

    Balanced on its own axis (axis_pin = 0.5) it only adds inertia to joint 1.
    """

    length: float = 0.30  # up the board
    width: float = 0.10  # along the tilt axis
    thickness: float = 0.012
    axis_pin: float = 0.5  # where joint 1 crosses it, from the bottom (0) to the top (1)
    pendulum_pin: float = 0.5  # where link 2 is pinned to it
    clearance: float = 0.002  # m, gap between the board, link 2, link 3...

    @property
    def mass(self):
        return HARDWOOD_DENSITY * self.length * self.width * self.thickness

    @property
    def centre(self):
        """Height of the centre of mass above the tilt axis."""
        return (0.5 - self.axis_pin) * self.length

    @property
    def pin_height(self):
        """Height of the pendulum's pin above the tilt axis."""
        return (self.pendulum_pin - self.axis_pin) * self.length

    @property
    def inertia(self):
        """About the tilt axis."""
        return self.mass * ((self.length**2 + self.thickness**2) / 12 + self.centre**2)

    def layer_depth(self, i):
        """d of the centre of swinging link i (0 = link 2), stacked toward the viewer."""
        pitch = LINK_DEPTH + self.clearance
        return -(self.thickness / 2 + pitch * (i + 1) - LINK_DEPTH / 2)

    def validate(self):
        if min(self.length, self.width, self.thickness) <= 0 or self.clearance < 0:
            raise ValueError("the frame's dimensions must be positive")
        if not (0 <= self.axis_pin <= 1 and 0 <= self.pendulum_pin <= 1):
            raise ValueError("frame pin locations must be between 0 and 1")


def worm_gearmotor():
    """A small worm gearmotor on joint 1. Rough estimates: check a datasheet.

    One "metre" of Actuator travel is one radian here (travel_per_rev = 2 pi), so its
    forces are torques in N*m and its reflected mass is an inertia in kg*m^2.
    """
    return Actuator(rated_voltage=6.0, stall_torque=3.0, max_rpm=4.0, gear_ratio=1000.0,
                    rotor_inertia=5e-7, travel_per_rev=2 * np.pi, efficiency=0.3,
                    backdrive_efficiency=-0.3, preload_friction=0.05)


@dataclass
class TiltConfig(SlidingConfig):
    """A SlidingConfig plus the frame. Also loads files saved by the slider app."""

    frame: Frame = field(default_factory=Frame)
    tilt_drive: Actuator = field(default_factory=worm_gearmotor)
    tilt_speed: float = np.radians(8)  # rad/s; the servo ramps no faster than this

    def __post_init__(self):
        if isinstance(self.frame, dict):  # from JSON
            self.frame = Frame(**self.frame)
        if isinstance(self.tilt_drive, dict):
            self.tilt_drive = Actuator(**self.tilt_drive)
        super().__post_init__()

    def validate(self):
        super().validate()
        self.frame.validate()
        self.tilt_drive.validate()
        if self.tilt_speed <= 0:
            raise ValueError("the tilt speed must be positive")


class TiltingPendulum(SlidingPendulum):
    def __init__(self, config, theta=None, s=None, tilt=0.0):
        self.tilt, self.tilt_rate = float(tilt), 0.0
        super().__init__(config, theta, s)
        self.drawn, self.held = [0.0, 0.0], [False, False]

    def configure(self, config):
        super().configure(config)
        n, frame = self.n, config.frame
        self.body_d = np.array([frame.layer_depth(i) for i in self.body_link])
        self.pin_height = frame.pin_height

        # Each body's second moments of mass along its length, width and thickness.
        # Everything that is not wood (weights, slug, minus the channel) has the
        # pocket's cross-section.
        wood = np.r_[[link.mass for link in config.links], 0.0]
        brass = self.body_m - wood
        across = (wood * LINK_WIDTH**2 + brass * SLUG_WIDTH**2) / 12
        deep = (wood * LINK_DEPTH**2 + brass * POCKET_DEPTH**2) / 12
        length = self.body_I - across
        # Inertia about Y is spin_along sin^2 + spin_across cos^2, summed per link.
        self.spin_along = np.bincount(self.body_link, across + deep, n)
        self.spin_across = np.bincount(self.body_link, length + deep, n)

        self.tilt_inertia = frame.inertia + config.tilt_drive.reflected_mass
        self.tilt_weight = frame.mass * frame.centre  # first moment about the axis
        self.D = np.pad(self.D, (0, 1))  # pin 1's friction is the gearbox's
        self.drives.append((n + 1, config.tilt_drive))

    @property
    def gravity(self):
        """In-plane gravity (m/s^2) at the present tilt."""
        return GRAVITY * np.cos(self.tilt)

    @property
    def tilt_energy(self):
        """J drawn by the tilt motor."""
        return self.drawn[1]

    @property
    def tilt_held(self):
        return self.held[1]

    # --- dynamics -----------------------------------------------------------

    def _pose(self):
        return np.array([*self.theta, self.s, self.tilt])

    def _speeds(self):
        return np.array([*self.omega, self.sdot, self.tilt_rate])

    def _set_pose(self, q):
        super()._set_pose(q)
        self.tilt = float(q[-1])

    def _set_speeds(self, v):
        super()._set_speeds(v)
        self.tilt_rate = float(v[-1])

    def _terms_at(self, q, v):
        n = self.n
        return self.terms(q[:n], q[n], v[:n], v[n], q[n + 1], v[n + 1])

    def _heights(self, theta, s):
        """Each body's height up the board from the tilt axis."""
        A, E = self._levers(s)
        return self.pin_height + A @ np.cos(theta) - E @ np.sin(theta)

    def terms(self, theta, s, omega, sdot, tilt=None, rate=None):
        """Mass matrix and generalized force; the tilt defaults to the present one."""
        tilt = self.tilt if tilt is None else tilt
        rate = self.tilt_rate if rate is None else rate
        n, m, d = self.n, self.body_m, self.body_d
        k = n + 1
        Jx, Jy, bx, by = self._kinematics(theta, s, omega, sdot)
        y = self._heights(theta, s)
        climb = Jy[:, :n] @ omega + Jy[:, n] * sdot  # speed up the board
        up = by - y * rate**2 + GRAVITY * np.cos(tilt)
        back = 2 * climb * rate - d * rate**2 - GRAVITY * np.sin(tilt)

        M = np.empty((n + 2, n + 2))
        M[:k, :k] = (Jx.T * m) @ Jx + (Jy.T * m) @ Jy
        M[self.diag, self.diag] += self.rot_inertia
        M[n, n] += self.rotor_mass
        M[k, :k] = M[:k, k] = -(m * d) @ Jy
        sin, cos = np.sin(theta), np.cos(theta)
        M[k, k] = (m @ (y**2 + d**2) + self.spin_along @ sin**2 + self.spin_across @ cos**2
                   + self.tilt_inertia)

        Q = np.empty(n + 2)
        Q[:k] = -Jx.T @ (m * bx) - Jy.T @ (m * up)
        Q[k] = m @ (d * up - y * back) + GRAVITY * self.tilt_weight * np.sin(tilt)
        twist = (self.spin_along - self.spin_across) * sin * cos * rate
        Q[:n] += twist * rate
        Q[k] -= 2 * twist @ omega
        return M, Q

    def step(self, voltage, tilt_voltage=None, dt=1e-3):
        """Advance by dt. A voltage of None leaves that motor open circuit."""
        self._advance((voltage, tilt_voltage), dt)

    def _end_stops(self):
        super()._end_stops()
        if abs(self.tilt) >= TILT_LIMIT:
            self.tilt = float(np.copysign(TILT_LIMIT, self.tilt))
            if self.tilt * self.tilt_rate > 0:
                self._stop_dead(self.n + 1)

    # --- readouts -----------------------------------------------------------

    def potential(self):
        y = self._heights(self.theta, self.s)
        up = self.body_m @ y + self.tilt_weight
        return GRAVITY * (up * np.cos(self.tilt) - self.body_m @ self.body_d * np.sin(self.tilt))

    def tilt_load(self):
        """Torque (N*m) the mechanism puts on joint 1 while it is held still,
        from weight and the swing."""
        return self._load(self.n + 1)[0]


class TiltServo:
    """Ramps the tilt to a target, then cuts power if the gears hold by themselves."""

    band = np.radians(1.0)  # error that gets full voltage
    wake = np.radians(1.5)  # error that restarts a resting motor

    def __init__(self, sim):
        self.setpoint = sim.tilt
        self.goal = sim.tilt
        self.resting = False

    def voltage(self, sim, target, dt):
        drive = sim.config.tilt_drive
        target = float(np.clip(target, -TILT_LIMIT, TILT_LIMIT))
        if target != self.goal or abs(target - sim.tilt) > self.wake:
            if self.resting:  # pick up from where the board really is
                self.setpoint = sim.tilt
            self.goal, self.resting = target, False
        if self.resting:
            return None
        stride = sim.config.tilt_speed * dt
        self.setpoint += float(np.clip(target - self.setpoint, -stride, stride))
        arrived = self.setpoint == target and abs(target - sim.tilt) < self.band
        if arrived and sim.tilt_held and drive.self_locking:
            self.resting = True
            return None
        return servo_voltage(self.setpoint, sim.tilt, drive.rated_voltage, self.band)
