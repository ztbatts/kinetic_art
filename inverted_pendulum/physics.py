"""Rigid-body dynamics of a planar N-link pendulum driven by a DC motor at its base.

Conventions
-----------
* SI units. x points right, y points up, gravity is -y.
* theta[i] is the ABSOLUTE angle of link i, counter-clockwise from straight up,
  so link i points along u = (-sin(theta), cos(theta)).
* Pin locations are fractions of the link's length, measured from its tail (0)
  to its head (1).

With absolute angles the equations of motion are compact:

    M(theta) * alpha = g*G*sin(theta) - [H * sin(ti - tj)] * omega^2 - D*omega + tau
    M_ij = H_ij * cos(ti - tj)

where H and G are constants that depend only on the geometry and masses.
"""

from dataclasses import asdict, dataclass, field
import json

import numpy as np

GRAVITY = 9.81
LINK_WIDTH = 0.02  # m, in the plane of motion
LINK_DEPTH = 0.01  # m, out of plane
HARDWOOD_DENSITY = 700.0  # kg/m^3 (oak/maple/walnut are roughly 600-750)
MAX_LINKS = 5
MIN_LENGTH, MAX_LENGTH = 0.04, 0.50


@dataclass
class Link:
    length: float = 0.30
    parent_pin: float = 0.35  # where this link is pinned to its parent
    child_pin: float = 0.90  # where the next link is pinned to this one

    @property
    def mass(self):
        return HARDWOOD_DENSITY * self.length * LINK_WIDTH * LINK_DEPTH

    @property
    def inertia(self):
        """About the centre of mass, for rotation in the plane."""
        return self.mass * (self.length**2 + LINK_WIDTH**2) / 12


@dataclass
class Motor:
    """Ideal DC gearmotor: no inductance, rotor inertia or gear losses.

    Specified at the output shaft by its rated-voltage stall torque and no-load
    speed, from which the torque/back-EMF constant and resistance follow.
    """

    stall_torque: float = 0.40  # N*m
    max_rpm: float = 90.0
    rated_voltage: float = 6.0

    @property
    def k(self):
        """Torque constant (N*m/A), equal to the back-EMF constant (V*s/rad)."""
        return self.rated_voltage / (self.max_rpm * 2 * np.pi / 60)

    @property
    def resistance(self):
        return self.k * self.rated_voltage / self.stall_torque

    def current(self, voltage, speed):
        """voltage=None means open circuit: no current, so the shaft coasts."""
        return 0.0 if voltage is None else (voltage - self.k * speed) / self.resistance


@dataclass
class Config:
    links: list = field(
        default_factory=lambda: [Link(0.36), Link(0.28), Link(0.20)]
    )
    motor: Motor = field(default_factory=Motor)
    joint_friction: float = 2e-4  # viscous, N*m*s/rad, same at every joint

    def __post_init__(self):
        if not 1 <= len(self.links) <= MAX_LINKS:
            raise ValueError(f"need 1-{MAX_LINKS} links, got {len(self.links)}")
        for link in self.links:
            if not MIN_LENGTH <= link.length <= MAX_LENGTH:
                raise ValueError(f"link length {link.length} m is out of range")
            if not (0 <= link.parent_pin <= 1 and 0 <= link.child_pin <= 1):
                raise ValueError("pin locations must be between 0 and 1")
        if min(self.motor.stall_torque, self.motor.max_rpm, self.motor.rated_voltage) <= 0:
            raise ValueError("motor parameters must be positive")
        if self.joint_friction < 0:
            raise ValueError("joint friction cannot be negative")

    def save(self, path):
        with open(path, "w") as f:
            json.dump(asdict(self), f, indent=2)

    @classmethod
    def load(cls, path):
        with open(path) as f:
            data = json.load(f)
        data["links"] = [Link(**link) for link in data["links"]]
        data["motor"] = Motor(**data["motor"])
        return cls(**data)


class Pendulum:
    def __init__(self, config, theta=None, omega=None):
        n = len(config.links)
        self.theta = np.zeros(n) if theta is None else np.array(theta, float)
        self.omega = np.zeros(n) if omega is None else np.array(omega, float)
        self.configure(config)

    def configure(self, config):
        """Precompute constants. Call again after changing config (same link count)."""
        self.config = config
        links = config.links
        n = len(links)
        length = np.array([l.length for l in links])
        parent = np.array([l.parent_pin for l in links])
        child = np.array([l.child_pin for l in links])
        self.mass = np.array([l.mass for l in links])
        self.inertia = np.array([l.inertia for l in links])
        # Signed distances along each link, from its parent pin:
        self.to_com = (0.5 - parent) * length
        self.to_child = (child - parent) * length
        outboard = np.array([self.mass[i + 1 :].sum() for i in range(n)])

        # First mass moment of each link, carrying everything beyond it as a
        # point mass at its child pin. Zero means gravity exerts no torque.
        self.G = self.mass * self.to_com + outboard * self.to_child
        H = np.diag(
            self.inertia + self.mass * self.to_com**2 + outboard * self.to_child**2
        )
        for i in range(n):
            for j in range(i + 1, n):
                H[i, j] = H[j, i] = self.to_child[i] * self.G[j]
        self.H = H

        # Joint friction acts on the relative speed across each joint.
        E = np.eye(n) - np.eye(n, k=-1)
        self.D = config.joint_friction * E.T @ E

    # --- dynamics -----------------------------------------------------------

    def mass_matrix(self, theta):
        return self.H * np.cos(theta[:, None] - theta)

    def conservative_accel(self, theta, omega):
        """Acceleration from gravity and inertia only (no friction, no motor)."""
        diff = theta[:, None] - theta
        rhs = GRAVITY * self.G * np.sin(theta) - (self.H * np.sin(diff)) @ omega**2
        return np.linalg.solve(self.H * np.cos(diff), rhs)

    def _drive_and_damp(self, voltage, dt):
        """Exactly integrate M*domega/dt = torque - D*omega with theta held fixed.

        Back-EMF on a short, light link is very stiff (time constants of tens of
        microseconds), which would make a plain explicit integrator blow up.
        """
        D = self.D
        torque = 0.0
        if voltage is not None:
            motor = self.config.motor
            D = D.copy()
            D[0, 0] += motor.k**2 / motor.resistance
            torque = motor.k * voltage / motor.resistance
        # With M = L*L^T and z = L^T*omega: dz/dt = f - S*z, S symmetric.
        L_inv = np.linalg.inv(np.linalg.cholesky(self.mass_matrix(self.theta)))
        rate, Q = np.linalg.eigh(L_inv @ D @ L_inv.T)
        rate = np.maximum(rate, 1e-12)
        z = Q.T @ np.linalg.solve(L_inv.T, self.omega)
        f = Q.T @ L_inv[:, 0] * torque
        z = z * np.exp(-rate * dt) - f * np.expm1(-rate * dt) / rate
        self.omega = L_inv.T @ (Q @ z)

    def step(self, voltage, dt=1e-3):
        """Advance by dt. voltage=None leaves the motor unpowered (coasting)."""
        self._drive_and_damp(voltage, dt / 2)

        th, om = self.theta, self.omega  # RK4 on the conservative part
        a1 = self.conservative_accel(th, om)
        om2 = om + dt / 2 * a1
        a2 = self.conservative_accel(th + dt / 2 * om, om2)
        om3 = om + dt / 2 * a2
        a3 = self.conservative_accel(th + dt / 2 * om2, om3)
        om4 = om + dt * a3
        a4 = self.conservative_accel(th + dt * om3, om4)
        self.theta = th + dt / 6 * (om + 2 * om2 + 2 * om3 + om4)
        self.omega = om + dt / 6 * (a1 + 2 * a2 + 2 * a3 + a4)

        self._drive_and_damp(voltage, dt / 2)

    # --- readouts -----------------------------------------------------------

    def joints(self):
        """(n, 2) positions of each link's parent pin; the base is the origin."""
        u = np.stack([-np.sin(self.theta), np.cos(self.theta)], axis=1)
        steps = self.to_child[:, None] * u
        return np.vstack([np.zeros(2), np.cumsum(steps, axis=0)[:-1]])

    def energy(self):
        kinetic = 0.5 * self.omega @ self.mass_matrix(self.theta) @ self.omega
        return kinetic + GRAVITY * self.G @ np.cos(self.theta)

    def motor_current(self, voltage):
        return self.config.motor.current(voltage, self.omega[0])


def pointing_voltage(target_angle, link_angle, rated_voltage, full_scale=np.pi / 4):
    """Voltage that turns the link toward a target angle by the shortest route.

    Proportional to the angular error, saturating at full_scale radians.
    """
    error = (target_angle - link_angle + np.pi) % (2 * np.pi) - np.pi
    return rated_voltage * float(np.clip(error / full_scale, -1, 1))
