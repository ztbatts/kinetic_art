"""Electromagnetic impulse drive: a magnet in link 1 swinging past a fixed coil.

Everything follows from one function of link 1's angle: the magnetic flux
linkage between magnet and coil, flux(phi), where phi is the magnet's angle from
the coil's centre line. Its slope, k = d(flux)/d(phi), sets both effects:

    torque on the link  =  k * current        (N*m/A)
    voltage in the coil =  k * speed          (V*s/rad, the same number)

so the electrical energy converted always equals the mechanical work done. The
flux comes from the dimensions: the coil's winding is a stack of current loops
with exact (elliptic integral) fields, averaged over the volume of a uniformly
magnetised cylinder. Air-cored coil: an iron core would add cogging torque.

Coil frame: origin at the coil's centre, +z along its axis toward the base pin.
"""

from dataclasses import dataclass

import numpy as np

MU0 = 4e-7 * np.pi
COPPER_RESISTIVITY = 1.72e-8  # ohm*m at 20 C
COPPER_DENSITY = 8960.0
MAGNET_DENSITY = 7500.0  # sintered neodymium


@dataclass
class CoilDrive:
    installed: bool = False
    # Magnet: a cylinder magnetised along its axis, which lies along link 1, with
    # its outer face flush with the end of the link.
    at_head: bool = False  # which end of link 1 (False: the tail)
    magnet_diameter: float = 0.008
    magnet_length: float = 0.015
    remanence: float = 1.30  # tesla; N42 is about 1.28-1.32, N52 about 1.43-1.48
    # Coil: a round winding aimed at the base pin.
    gap: float = 0.005  # magnet face to nearest winding at closest approach
    angle: float = 0.0175  # position around the base pin, rad, from straight down;
    # 1 degree off centre so the start pulse can tip a resting magnet off
    inner_diameter: float = 0.010
    outer_diameter: float = 0.030
    height: float = 0.012
    wire_diameter: float = 0.20e-3  # bare copper
    # Set these from a datasheet or meter to override the values computed above.
    turns: int | None = None
    resistance: float | None = None
    inductance: float | None = None
    # Driver: a one-way switch to the supply, with a flyback diode on the coil.
    voltage: float = 5.0
    diode_drop: float = 0.7
    pulse: float = 0.040  # s, longest push after the magnet passes the coil
    max_rpm: float = 40.0  # no push if link 1 is already faster than this
    # After a pass faster than max_rpm, coast until a pass slower than this. At or
    # above max_rpm it has no effect: every pass below max_rpm gets a push.
    resume_rpm: float = 200.0
    start_pulse: float = 0.150  # s, pulse to wake it from rest; 0 disables
    start_after: float = 3.0  # s without a pass before trying a start pulse

    def validate(self):
        positive = ("magnet_diameter", "magnet_length", "remanence", "gap", "inner_diameter",
                    "height", "wire_diameter", "voltage")
        for name in positive:
            if getattr(self, name) <= 0:
                raise ValueError(f"coil drive: {name} must be positive")
        if self.outer_diameter <= self.inner_diameter:
            raise ValueError("coil drive: outer diameter must exceed inner diameter")
        if min(self.diode_drop, self.pulse, self.max_rpm, self.resume_rpm, self.start_pulse, self.start_after) < 0:
            raise ValueError("coil drive: diode drop, pulses, speeds and start delay cannot be negative")
        if self.winding_turns < 1:
            raise ValueError("coil drive: no room for a single turn")

    # --- winding ------------------------------------------------------------

    @property
    def winding_turns(self):
        """Neat square-packed layers of enamelled wire, unless given."""
        if self.turns is not None:
            return self.turns
        pitch = 1.1 * self.wire_diameter  # enamel adds roughly 10%
        build = (self.outer_diameter - self.inner_diameter) / 2
        return int(build / pitch + 1e-9) * int(self.height / pitch + 1e-9)

    @property
    def wire_length(self):
        return self.winding_turns * np.pi * (self.inner_diameter + self.outer_diameter) / 2

    @property
    def coil_resistance(self):
        if self.resistance is not None:
            return self.resistance
        return COPPER_RESISTIVITY * self.wire_length / (np.pi * self.wire_diameter**2 / 4)

    @property
    def coil_inductance(self):
        """Wheeler's formula for a multilayer air coil, good to a few percent."""
        if self.inductance is not None:
            return self.inductance
        radius = (self.inner_diameter + self.outer_diameter) / 4
        build = (self.outer_diameter - self.inner_diameter) / 2
        return 31.6e-6 * self.winding_turns**2 * radius**2 / (
            6 * radius + 9 * self.height + 10 * build)

    @property
    def magnet_mass(self):
        return MAGNET_DENSITY * np.pi * self.magnet_diameter**2 / 4 * self.magnet_length

    # --- field --------------------------------------------------------------

    def field_per_amp(self, rho, z, order=4):
        """(B_rho, B_z) in T/A at radius rho from the coil axis and height z."""
        x, w = np.polynomial.legendre.leggauss(order)
        r_in, r_out = self.inner_diameter / 2, self.outer_diameter / 2
        radii = r_in + (r_out - r_in) * (x + 1) / 2
        heights = self.height / 2 * x
        a, h = np.meshgrid(radii, heights, indexing="ij")
        weight = np.outer(w, w) / 4 * self.winding_turns
        b_rho, b_z = loop_field(a, np.asarray(rho)[..., None, None], np.asarray(z)[..., None, None] - h)
        return (b_rho * weight).sum((-1, -2)), (b_z * weight).sum((-1, -2))

    def flux_linkage(self, centre, axis, order=4):
        """Flux through the coil (Wb-turns) from the magnet, at any 3D pose.

        By reciprocity this is (magnetisation) . (coil field per amp), integrated
        over the magnet. centre and axis are (..., 3) arrays in the coil frame.
        """
        centre, axis = np.asarray(centre, float), np.asarray(axis, float)
        helper = np.where(np.abs(axis[..., 1:2]) < 0.9, [0.0, 1.0, 0.0], [1.0, 0.0, 0.0])
        e1 = np.cross(axis, helper)
        e1 /= np.linalg.norm(e1, axis=-1, keepdims=True)
        e2 = np.cross(axis, e1)
        x, w = np.polynomial.legendre.leggauss(order)
        along = self.magnet_length / 2 * x
        radii = self.magnet_diameter / 2 * np.sqrt((x + 1) / 2)  # equal-area discs
        spokes = np.arange(2 * order) * np.pi / order + np.pi / (4 * order)
        s, r, t = (v.ravel() for v in np.meshgrid(along, radii, spokes, indexing="ij"))
        weight = (w[:, None, None] * w[None, :, None] * np.ones(2 * order)).ravel() / (8 * order)
        p = (centre[..., None, :] + s[:, None] * axis[..., None, :]
             + (r * np.cos(t))[:, None] * e1[..., None, :]
             + (r * np.sin(t))[:, None] * e2[..., None, :])
        rho = np.hypot(p[..., 0], p[..., 1])
        b_rho, b_z = self.field_per_amp(rho, p[..., 2], order)
        radial = (p[..., 0] * axis[..., 0:1] + p[..., 1] * axis[..., 1:2]) / np.maximum(rho, 1e-12)
        b_along = b_rho * radial + b_z * axis[..., 2:3]
        volume = np.pi * self.magnet_diameter**2 / 4 * self.magnet_length
        return self.remanence / MU0 * volume * (b_along * weight).sum(-1)

    def flux_at(self, phi, tip_radius, order=4):
        """Flux linkage with the magnet phi radians past the coil's centre line.

        tip_radius is the distance from the base pin to the magnet's outer face.
        Signed so that positive current repels the magnet.
        """
        phi = np.asarray(phi, float)
        pivot = tip_radius + self.gap + self.height / 2
        reach = tip_radius - self.magnet_length / 2
        outward = np.stack([np.sin(phi), np.zeros_like(phi), -np.cos(phi)], axis=-1)
        return self.flux_linkage(np.array([0, 0, pivot]) + reach * outward, outward, order)

    def slope_at(self, phi, tip_radius, order=4, h=1e-4):
        """k = d(flux)/d(phi)."""
        phi = np.asarray(phi, float)
        hi, lo = self.flux_at(np.stack([phi + h, phi - h]), tip_radius, order)
        return (hi - lo) / (2 * h)


def loop_field(a, rho, z):
    """(B_rho, B_z) per amp of a circular loop of radius a, via elliptic integrals."""
    outer = (a + rho) ** 2 + z**2
    inner = (a - rho) ** 2 + z**2
    m = 4 * a * rho / outer
    # Complete elliptic integrals K(m) and E(m) by the arithmetic-geometric mean.
    x, y = np.ones_like(m), np.sqrt(inner / outer)
    c_sum, factor = m / 2, 1.0
    for _ in range(6):
        x, y, c = (x + y) / 2, np.sqrt(x * y), (x - y) / 2
        c_sum = c_sum + factor * c**2
        factor *= 2
    K = np.pi / (2 * x)
    E = K * (1 - c_sum)
    scale = MU0 / (2 * np.pi * np.sqrt(outer))
    b_z = scale * (K + (a**2 - rho**2 - z**2) / inner * E)
    safe = np.where(rho > 1e-9, rho, 1.0)
    b_rho = np.where(rho > 1e-9, scale * z / safe * (-K + (a**2 + rho**2 + z**2) / inner * E), 0.0)
    return b_rho, b_z


class CoilCircuit:
    """Coil current, switching logic and energy bookkeeping for one simulation."""

    def __init__(self, drive, tip_radius):
        self.current = 0.0
        self.powered = True  # lets the user turn the supply off
        self.pulse_left = 0.0
        self.pushes = 0
        self.since_pass = 0.0
        self.coasting = False
        self.supply_energy = 0.0
        self.emf = 0.0
        self.previous_phi = None
        self.configure(drive, tip_radius)

    def configure(self, drive, tip_radius):
        self.drive = drive
        self.R, self.L = drive.coil_resistance, drive.coil_inductance
        # The slope is odd in phi and concentrated near 0, so tabulate one side
        # with fine spacing there. Widths scale with coil size over arm length.
        width = (drive.outer_diameter / 2 + drive.gap) / max(tip_radius, 1e-3)
        u = np.linspace(0, np.arcsinh(np.pi / width), 80)
        phi = width * np.sinh(u)
        slope = drive.slope_at(phi, tip_radius)
        slope[0] = 0.0
        self.phi_table, self.slope_table = phi, slope

    def phi(self, theta):
        """Magnet angle past the coil, wrapped to +-pi, from link 1's angle."""
        end = theta + (0 if self.drive.at_head else np.pi)
        return (end - (np.pi + self.drive.angle) + np.pi) % (2 * np.pi) - np.pi

    def slope(self, phi):
        return np.sign(phi) * np.interp(abs(phi), self.phi_table, self.slope_table)

    def update_switch(self, phi, omega, dt):
        """Push as the magnet passes the coil, unless it is already fast.

        With no pass for a while, try a longer start pulse. A resting magnet is in
        unstable equilibrium over the energised coil, so any offset tips it off.
        """
        previous, self.previous_phi = self.previous_phi, phi
        self.pulse_left = max(0.0, self.pulse_left - dt)
        self.since_pass += dt
        if not self.powered:
            self.pulse_left = self.since_pass = 0.0
        elif previous is not None and previous * phi <= 0 and previous != phi and abs(phi - previous) < 1:
            rpm = abs(omega) * 60 / (2 * np.pi)
            if rpm > self.drive.max_rpm:
                self.coasting = True
            elif rpm <= min(self.drive.resume_rpm, self.drive.max_rpm):
                self.coasting = False
            self.pulse_left = 0.0 if self.coasting else self.drive.pulse
            self.pushes += not self.coasting
            self.since_pass = 0.0
        elif self.drive.start_pulse and self.since_pass > self.drive.start_after:
            self.pulse_left = self.drive.start_pulse
            self.pushes += 1
            self.since_pass = 0.0

    def advance(self, theta, omega, dt):
        """Advance the current by dt with the link held fixed; return mean torque."""
        k = self.slope(self.phi(theta))
        self.emf = k * omega
        on = self.pulse_left > 0
        drive_voltage = self.drive.voltage if on else -self.drive.diode_drop
        settled = (drive_voltage - self.emf) / self.R
        start, rate = self.current, self.R / self.L
        end = settled + (start - settled) * np.exp(-rate * dt)
        if not on and end <= 0:
            # The diode only conducts forwards: current stops when it hits zero.
            time = np.log1p(start / -settled) / rate if start > 0 else 0.0
            end = 0.0
        else:
            time = dt
        charge = settled * time + (start - end) / rate  # integral of current
        self.current = end
        if on:
            self.supply_energy += self.drive.voltage * charge
        return k * charge / dt
