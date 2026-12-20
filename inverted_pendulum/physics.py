"""Rigid-body dynamics of a planar N-link pendulum.

Link 1 can be driven by a DC motor at its pin, by a magnet and coil (coil.py), or both.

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

from coil import CoilCircuit, CoilDrive

GRAVITY = 9.81
LINK_WIDTH = 0.02  # m, in the plane of motion
LINK_DEPTH = 0.01  # m, out of plane
HARDWOOD_DENSITY = 700.0  # kg/m^3 (oak/maple/walnut are roughly 600-750)
AIR_DENSITY = 1.2
# Hidden weights: brass slugs let into a pocket that leaves 2 mm (width) and 1 mm
# (depth) of wood all round, and 5 mm at the end of the link.
WEIGHT_DENSITY = 8500.0
WEIGHT_SECTION = (LINK_WIDTH - 0.004) * (LINK_DEPTH - 0.002)
WEIGHT_CAP = 0.005
MAX_LINKS = 5
MIN_LENGTH, MAX_LENGTH = 0.04, 0.50


@dataclass
class Link:
    length: float = 0.30
    parent_pin: float = 0.35  # where this link is pinned to its parent
    child_pin: float = 0.90  # where the next link is pinned to this one
    tail_weight: float = 0.0  # kg of brass hidden in each end
    head_weight: float = 0.0

    @property
    def mass(self):
        return HARDWOOD_DENSITY * self.length * LINK_WIDTH * LINK_DEPTH

    @property
    def inertia(self):
        """About the centre of mass, for rotation in the plane."""
        return self.mass * (self.length**2 + LINK_WIDTH**2) / 12

    def weight_spans(self, magnet=(0.0, 0.0)):
        """(start, end) of the tail and head weights, measured from the tail.

        magnet gives the magnet's length at the tail and head. A weight sits just
        inboard of it.
        """
        tail, head = max(WEIGHT_CAP, magnet[0]), max(WEIGHT_CAP, magnet[1])
        per_metre = WEIGHT_DENSITY * WEIGHT_SECTION
        return ((tail, tail + self.tail_weight / per_metre),
                (self.length - head - self.head_weight / per_metre, self.length - head))

    def fit_weights(self, magnet=(0.0, 0.0)):
        """Shrink the weights if they would not fit inside the link."""
        room = self.length - max(WEIGHT_CAP, magnet[0]) - max(WEIGHT_CAP, magnet[1])
        wanted = (self.tail_weight + self.head_weight) / (WEIGHT_DENSITY * WEIGHT_SECTION)
        if wanted > room:
            shrink = max(room, 0) / wanted * (1 - 1e-9)
            self.tail_weight *= shrink
            self.head_weight *= shrink

    def balance(self, magnet=(0.0, 0.0)):
        """(mass, centre of mass from the tail, inertia about it) with weights."""
        parts = [(self.mass, self.length / 2, self.inertia)]
        for start, end in self.weight_spans(magnet):
            # Brass replaces wood, so count only the extra density.
            extra = (WEIGHT_DENSITY - HARDWOOD_DENSITY) * WEIGHT_SECTION * (end - start)
            size = (end - start) ** 2 + (LINK_WIDTH - 0.004) ** 2
            parts.append((extra, (start + end) / 2, extra * size / 12))
        mass = sum(m for m, _, _ in parts)
        com = sum(m * at for m, at, _ in parts) / mass
        return mass, com, sum(i + m * (at - com) ** 2 for m, at, i in parts)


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
    joint_friction: float = 5e-5  # viscous, N*m*s/rad, same at every joint
    drag_coefficient: float = 1.5  # air drag on the links' 1 cm edges; 0 disables
    coil: CoilDrive = field(default_factory=CoilDrive)

    def __post_init__(self):
        if not 1 <= len(self.links) <= MAX_LINKS:
            raise ValueError(f"need 1-{MAX_LINKS} links, got {len(self.links)}")
        for link in self.links:
            if not MIN_LENGTH <= link.length <= MAX_LENGTH:
                raise ValueError(f"link length {link.length} m is out of range")
            if min(link.tail_weight, link.head_weight) < 0:
                raise ValueError("weights cannot be negative")
            if not (0 <= link.parent_pin <= 1 and 0 <= link.child_pin <= 1):
                raise ValueError("pin locations must be between 0 and 1")
        if min(self.motor.stall_torque, self.motor.max_rpm, self.motor.rated_voltage) <= 0:
            raise ValueError("motor parameters must be positive")
        if min(self.joint_friction, self.drag_coefficient) < 0:
            raise ValueError("friction and drag cannot be negative")
        self.coil.validate()
        for i, link in enumerate(self.links):
            tail, head = link.weight_spans(self.magnet_in(i))
            if tail[1] > head[0]:
                raise ValueError(f"link {i + 1}: hidden weights do not fit")

    def magnet_in(self, i):
        """Length of magnet in the (tail, head) of link i."""
        if i > 0 or not self.coil.installed:
            return 0.0, 0.0
        length = self.coil.magnet_length
        return (0.0, length) if self.coil.at_head else (length, 0.0)

    def save(self, path):
        with open(path, "w") as f:
            json.dump(asdict(self), f, indent=2)

    @classmethod
    def load(cls, path):
        with open(path) as f:
            data = json.load(f)
        data["links"] = [Link(**link) for link in data["links"]]
        data["motor"] = Motor(**data["motor"])
        data["coil"] = CoilDrive(**data.get("coil", {}))
        return cls(**data)


class Pendulum:
    def __init__(self, config, theta=None, omega=None):
        n = len(config.links)
        self.theta = np.zeros(n) if theta is None else np.array(theta, float)
        self.omega = np.zeros(n) if omega is None else np.array(omega, float)
        self.circuit = None
        self.configure(config)

    def configure(self, config):
        """Precompute constants. Call again after changing config (same link count)."""
        self.config = config
        links = config.links
        n = len(links)
        length = np.array([l.length for l in links])
        parent = np.array([l.parent_pin for l in links])
        child = np.array([l.child_pin for l in links])
        self.mass, com, self.inertia = np.array(
            [l.balance(config.magnet_in(i)) for i, l in enumerate(links)]).T
        # Signed distances along each link, from its parent pin:
        self.to_com = com - parent * length
        self.to_child = (child - parent) * length
        self._add_coil_drive(config.coil, links[0])
        outboard = np.array([self.mass[i + 1 :].sum() for i in range(n)])

        # Sample points along each link for air drag: distance from the parent pin,
        # and drag force per (m/s)^2 for the stretch of link each one represents.
        x, w = np.polynomial.legendre.leggauss(6)
        self.drag_at = ((x + 1) / 2 - parent[:, None]) * length[:, None]
        self.drag_factor = (0.5 * AIR_DENSITY * config.drag_coefficient * LINK_DEPTH
                            * length[:, None] * w / 2)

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

    def _add_coil_drive(self, coil, link):
        """Put the magnet's mass in link 1 and set up the coil circuit."""
        if not coil.installed:
            self.circuit = None
            return
        tip = link.length * ((1 - link.parent_pin) if coil.at_head else link.parent_pin)
        magnet = coil.magnet_mass
        at = (tip - coil.magnet_length / 2) * (1 if coil.at_head else -1)
        wood, com = self.mass[0], self.to_com[0]
        total = wood + magnet
        self.inertia[0] += (wood * magnet / total * (at - com) ** 2
                            + magnet * (0.75 * coil.magnet_diameter**2 + coil.magnet_length**2) / 12)
        self.to_com[0] = (wood * com + magnet * at) / total
        self.mass[0] = total
        if self.circuit is None:
            self.circuit = CoilCircuit(coil, tip)
        else:
            self.circuit.configure(coil, tip)

    # --- dynamics -----------------------------------------------------------

    def mass_matrix(self, theta):
        return self.H * np.cos(theta[:, None] - theta)

    def conservative_accel(self, theta, omega):
        """Acceleration from gravity and inertia only (no friction, no motor)."""
        diff = theta[:, None] - theta
        rhs = GRAVITY * self.G * np.sin(theta) - (self.H * np.sin(diff)) @ omega**2
        return np.linalg.solve(self.H * np.cos(diff), rhs)

    def air_drag(self):
        """Torque on each link angle from quasi-steady drag normal to each link."""
        normal = np.stack([-np.cos(self.theta), -np.sin(self.theta)], axis=1)
        pin_velocity = np.cumsum((self.to_child * self.omega)[:, None] * normal, axis=0)
        pin_velocity = np.vstack([np.zeros(2), pin_velocity[:-1]])
        speed = (pin_velocity * normal).sum(1)[:, None] + self.drag_at * self.omega[:, None]
        force = -self.drag_factor * np.abs(speed) * speed
        total = force.sum(1)[:, None] * normal
        beyond = total.sum(0) - np.cumsum(total, axis=0)  # carried through the child pin
        return (force * self.drag_at).sum(1) + self.to_child * (beyond * normal).sum(1)

    def _drive_and_damp(self, voltage, dt):
        """Exactly integrate M*domega/dt = torque - D*omega with theta held fixed.

        Coil torque and air drag are gentle, so they are held constant over dt.

        Back-EMF on a short, light link is very stiff (time constants of tens of
        microseconds), which would make a plain explicit integrator blow up.
        """
        D = self.D
        torque = self.air_drag()
        if self.circuit:
            torque[0] += self.circuit.advance(self.theta[0], self.omega[0], dt)
        if voltage is not None:
            motor = self.config.motor
            D = D.copy()
            D[0, 0] += motor.k**2 / motor.resistance
            torque[0] += motor.k * voltage / motor.resistance
        # With M = L*L^T and z = L^T*omega: dz/dt = f - S*z, S symmetric.
        L_inv = np.linalg.inv(np.linalg.cholesky(self.mass_matrix(self.theta)))
        rate, Q = np.linalg.eigh(L_inv @ D @ L_inv.T)
        rate = np.maximum(rate, 1e-12)
        z = Q.T @ np.linalg.solve(L_inv.T, self.omega)
        f = Q.T @ (L_inv @ torque)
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

        if self.circuit:
            self.circuit.update_switch(self.circuit.phi(self.theta[0]), self.omega[0], dt)
        self._drive_and_damp(voltage, dt / 2)

    # --- readouts -----------------------------------------------------------

    def joints(self):
        """(n, 2) positions of each link's parent pin; the base is the origin."""
        u = np.stack([-np.sin(self.theta), np.cos(self.theta)], axis=1)
        steps = self.to_child[:, None] * u
        return np.vstack([np.zeros(2), np.cumsum(steps, axis=0)[:-1]])

    def natural_periods(self):
        """Each link's small-swing period (s) with every other link held at a fixed
        angle. Infinite for a perfectly balanced link."""
        with np.errstate(divide="ignore"):
            return 2 * np.pi * np.sqrt(np.diag(self.H) / (GRAVITY * np.abs(self.G)))

    def couplings(self):
        """Strength (0-1) with which each link and the next drive each other.

        For two links with equal periods T, a small-swing exchange of energy takes
        about T / coupling.
        """
        d = np.diag(self.H)
        return np.abs(np.diag(self.H, 1)) / np.sqrt(d[:-1] * d[1:])

    def hang(self):
        """Settle at rest in the lowest position."""
        self.theta = np.where(self.G > 0, np.pi, 0.0)
        self.omega = np.zeros_like(self.theta)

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
