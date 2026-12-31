"""Swing link 1 up to the top by pumping, the way a child works a playground swing.

Link 2 hangs from joint 2 with the carriage below the pivot, so it stays close to
vertical. Sliding the carriage up it while link 1 passes the bottom of its swing,
and back down while link 1 is at the end of its swing, lifts the weight when it
is "heavy" (joint 2 is accelerating upward) and lowers it when it is "light". The
difference is work done on link 1. The gain is a fixed share of the swing's
energy per stroke, so the swing grows exponentially from any small start.

Each stroke is timed so that its middle falls on the bottom (or the end) of the
swing, by running a simple-pendulum model of link 1 half a stroke ahead.

Once link 1 has the energy to reach the top the policy stops pumping, and pumps
in reverse if there is too much.
"""

import numpy as np

from slider import END_MARGIN, GRAVITY, servo_voltage


def link1_swing(sim):
    """(inertia about joint 1, gravity moment) of link 1 with link 2 and the
    carriage counted as a weight at joint 2."""
    lever = sim._levers(sim.s)[0][:, 0]
    return sim.body_m @ lever**2 + sim.rot_inertia[0], sim.body_m @ lever


def link1_energy(sim):
    """(energy of link 1's swing above hanging at rest, energy needed to reach the
    top), in joules."""
    inertia, moment = link1_swing(sim)
    top = 2 * GRAVITY * abs(moment)
    height = 1 + np.sign(moment) * np.cos(sim.theta[0])
    return 0.5 * inertia * sim.omega[0] ** 2 + top / 2 * height, top


class SwingUp:
    """Call volts(sim, dt) every control period.

    level     energy to hold, as a multiple of what just reaches the top
    inner     how close (m) the carriage may come to the point where link 2
              balances. Closer means a longer stroke, but link 2 gets floppy.
    lead      where in the stroke the bottom or end of the swing should fall:
              0.5 is the middle
    """

    def __init__(self, sim, level=1.0, inner=0.010, lead=0.5, band=0.05, speed=0.85):
        """`sim` is the machine as designed. The one being driven may differ."""
        if sim.n < 2 or sim.host != 1:
            raise ValueError("swing-up needs the sliding mass on link 2")
        self.level, self.band, self.lead, self.speed = level, band, lead, speed
        self.inertia, self.moment = link1_swing(sim)
        self.max_speed = sim.config.actuator.max_speed
        along = sim.gravity_moments(0.0)[0][1]
        balance = -along / sim.body_m[-1]  # carriage position that balances link 2
        # Work on the longer side of the pivot, where the carriage hangs lowest.
        self.side = 1.0 if sim.hi - balance >= balance - sim.lo else -1.0
        self.low = sim.hi - END_MARGIN if self.side > 0 else sim.lo + END_MARGIN
        self.high = balance + self.side * inner
        self.lifted = False
        self.mode = "pump"

    @property
    def label(self):
        return f"swing-up ({self.mode})"

    def coming(self, sim, within):
        """Which of "bottom" or "end" link 1 reaches in the next `within` seconds,
        if either. The end is where it stops and turns back, or the top."""
        moment = self.moment
        rate = GRAVITY * moment / self.inertia
        angle, speed = sim.theta[0], sim.omega[0]
        steps = max(int(np.ceil(within / 0.01)), 1)
        h = within / steps
        for _ in range(steps):  # semi-implicit Euler
            new_speed = speed + rate * np.sin(angle) * h
            new_angle = angle + new_speed * h
            if new_speed * speed < 0 or np.sin(new_angle) * np.sin(angle) < 0:
                at_bottom = new_speed * speed >= 0 and np.cos(new_angle) * moment < 0
                return "bottom" if at_bottom else "end"
            angle, speed = new_angle, new_speed
        return None

    def target(self, sim, dt=None):
        """Where the carriage should be heading."""
        top = 2 * GRAVITY * abs(self.moment)
        height = 1 + np.sign(self.moment) * np.cos(sim.theta[0])
        energy = 0.5 * self.inertia * sim.omega[0] ** 2 + top / 2 * height
        want = self.level * top
        if energy < want:
            self.mode = "pump"
        elif energy > want * (1 + self.band):
            self.mode = "brake"
        elif self.mode == "pump":
            self.mode = "coast"
        if self.mode != "coast":
            stroke = abs(self.low - self.high) / (self.speed * self.max_speed)
            event = self.coming(sim, self.lead * stroke)
            if event:
                self.lifted = (event == "bottom") == (self.mode == "pump")
        return self.high if self.lifted else self.low

    def volts(self, sim, dt=None):
        return servo_voltage(self.target(sim), sim.s, sim.config.actuator.rated_voltage)
