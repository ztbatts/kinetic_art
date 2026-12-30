"""The machine as drawn in ../cad, as a model for slider.py.

Link 1 is the counterweighted link, link 2 the rail hung from its middle, and the
"slug" is link 3: the carriage with the cell, motor and electronics. Masses and
lengths come from ../cad/dimensions.txt, so the two stay in step.
"""

from dataclasses import dataclass
from pathlib import Path
import sys

import numpy as np

from physics import Link
from slider import Actuator, SlidingConfig, Slug

sys.path.append(str(Path(__file__).resolve().parent.parent / "cad"))
from equations import load  # noqa: E402


@dataclass
class Rigid(Link):
    """A link given as point and bar masses: (kg, m from the tail, own inertia)."""

    parts: tuple = ()

    def balance(self, magnet=(0.0, 0.0)):
        mass = sum(p[0] for p in self.parts)
        centre = sum(p[0] * p[1] for p in self.parts) / mass
        return mass, centre, sum(p[2] + p[0] * (p[1] - centre) ** 2 for p in self.parts)


@dataclass
class Carriage(Slug):
    """Link 3. It rides outside link 2, so nothing is cut out of that link."""

    body_length: float = 0.05  # m along the rail
    body_width: float = 0.06

    @property
    def length(self):
        return self.body_length

    @property
    def inertia(self):
        return self.mass * (self.body_length**2 + self.body_width**2) / 12

    @property
    def hidden(self):
        return False


def bar(mass, centre, length):
    return mass, centre, mass * length**2 / 12


def motor(volts=3.7):
    """Pololu 50:1 micro metal gearmotor (rated at 6 V) on a 16-tooth, module 0.5
    pinion. Speed and torque scale with the supply voltage."""
    k = volts / 6
    return Actuator(volts, 0.86 * 0.0980665 * k, 590 * k, 51.45, 1.5e-8, np.pi * 0.008,
                    0.85, 0.4, 0.1)


def built(joint_friction=1e-4, volts=3.7, side_offset=0.0, pin=0.0, **dimensions):
    """SlidingConfig of the CAD design. `pin` is how far (m) link 2's pivot is from
    its middle: 0, 0.01, 0.02 or 0.03 are drilled. Other keyword arguments override
    dimensions.txt (millimetres and grams), e.g. counterbalance=0.8."""
    v = load(**dimensions)
    g, mm = 1e-3, 1e-3
    arm, reach = v["cw_arm"] * mm, v["link1_length"] * mm
    total, rail = arm + reach, v["link2_length"] * mm
    cw = v["cw_mass"] * g
    link1 = Rigid(total, arm / total, 1.0, parts=(
        bar(v["bar_line"] * total, total / 2, total),  # g/mm times m is kg
        (cw, 0.0, cw * 0.014**2 / 2),
        (v["joint2_mass"] * g + 0.003, total, 0.0)))
    rack_centre = rail / 2 + (v["rack_hi"] - v["rack_lo"]) / 2 * mm
    link2 = Rigid(rail, 0.5 - pin / rail, 0.95, parts=(
        bar(v["link2_mass"] * g, rail / 2, rail),
        bar(v["rack_mass"] * g, rack_centre, v["rack_length"] * mm),
        (0.001, 0.004, 0.0), (0.001, rail - 0.004, 0.0)))  # stop screws
    length = v["carriage_length"] * mm
    half = (v["travel"] * mm + length) / 2
    carriage = Carriage(v["carriage_mass"] * g, 0.5 - half / rail, 0.5 + half / rail,
                        side_offset, length, (v["carriage_side"] + 30.8) * mm)
    return SlidingConfig([link1, link2], 1, carriage, motor(volts),
                         joint_friction=joint_friction)
