"""Interactive N-link pendulum. Run `python app.py`, or `python app.py my_config.json`.

The coil drive kicks the magnet in link 1 each time it swings past. Hold the left
mouse button to move link 1 by hand (or motor): it chases the cursor.
"""

import sys
from pathlib import Path

import numpy as np
import pygame
import pygame.gfxdraw

from coil import CoilDrive
from physics import (
    GRAVITY, LINK_WIDTH, MAX_LENGTH, MAX_LINKS, MIN_LENGTH,
    Config, Link, Pendulum, pointing_voltage,
)

DT = 1e-3
MAX_FRAME = 0.05  # s; if the computer stalls, slow down rather than jump ahead
PANEL = 300  # left: structure
COIL_PANEL = 300  # right: coil drive and readouts
DEFAULT_SAVE = Path(__file__).with_name("config.json")

WALL, PANEL_BG = (238, 234, 226), (250, 248, 244)
INK, MUTED, TRACK, ACCENT = (52, 44, 38), (128, 118, 108), (218, 210, 198), (176, 92, 40)
WOODS = [(150, 98, 60), (196, 148, 98), (120, 74, 48), (214, 176, 128), (168, 112, 72)]
POST = (104, 78, 58)
COPPER, COPPER_HOT, STEEL = (184, 115, 72), (255, 150, 40), (150, 154, 160)
BRASS = (206, 172, 84)  # hidden weights are drawn so you can see them


def demo_config():
    """Two links that trade energy back and forth, kept going by the coil. See README."""
    return Config(
        [Link(0.43, 0.692, 0.97, tail_weight=0.024),
         Link(0.39, 0.41, 0.90, tail_weight=0.020, head_weight=0.020)],
        coil=CoilDrive(installed=True, magnet_length=0.020, gap=0.003, outer_diameter=0.040,
                       height=0.020, wire_diameter=0.40e-3, voltage=5.0, pulse=0.030,
                       max_rpm=42),
    )


class Slider:
    def __init__(self, label, lo, hi, get, set_, fmt, step):
        self.label, self.lo, self.hi, self.step = label, lo, hi, step
        self.get, self.set, self.fmt = get, set_, fmt
        self.rect = pygame.Rect(0, 0, 0, 0)

    def drag(self, x):
        frac = np.clip((x - self.rect.x) / self.rect.w, 0, 1)
        value = self.lo + frac * (self.hi - self.lo)
        self.set(float(np.clip(round(value / self.step) * self.step, self.lo, self.hi)))

    def draw(self, screen, font, x, y, w):
        self.rect = pygame.Rect(x + 92, y, w - 92 - 84, 20)
        value = self.get()
        frac = np.clip((value - self.lo) / (self.hi - self.lo), 0, 1)
        cy, knob = self.rect.centery, self.rect.x + int(frac * self.rect.w)
        screen.blit(font.render(self.label, True, INK), (x, y + 1))
        pygame.draw.line(screen, TRACK, (self.rect.x, cy), (self.rect.right, cy), 4)
        pygame.draw.line(screen, ACCENT, (self.rect.x, cy), (knob, cy), 4)
        pygame.draw.circle(screen, ACCENT, (knob, cy), 7)
        text = font.render(self.fmt(value), True, MUTED)
        screen.blit(text, (x + w - text.get_width(), y + 1))


def attr_slider(label, lo, hi, obj, name, fmt, step):
    return Slider(label, lo, hi, lambda: getattr(obj, name),
                  lambda v: setattr(obj, name, v), fmt, step)


def mm_slider(label, lo, hi, obj, name, step=0.5, digits=1):
    """Millimetre slider for a field stored in metres."""
    return Slider(label, lo, hi, lambda: getattr(obj, name) * 1e3,
                  lambda v: setattr(obj, name, v / 1e3), lambda v: f"{v:.{digits}f} mm", step)


class App:
    def __init__(self, config, size=(1360, 760)):
        pygame.init()
        self.screen = pygame.display.set_mode(size, pygame.RESIZABLE)
        pygame.display.set_caption("Inverted pendulum")
        self.font = pygame.font.SysFont("segoeui,helveticaneue,arial", 14)
        self.bold = pygame.font.SysFont("segoeui,helveticaneue,arial", 14, bold=True)
        self.config = config
        # Links beyond the active count are kept so their settings survive.
        self.all_links = config.links + [Link(0.20) for _ in range(MAX_LINKS - len(config.links))]
        self.dragging = None
        self.energized = False
        self.paused = False
        self.accumulator = 0.0
        self.voltage = None
        self.message, self.message_time = "", 0.0
        self.sim = None
        self.scroll = 0  # left panel, for designs with many links
        self.panel_height = 0
        self.build_sliders()
        self.reset()
        self.coil_power = 0.0  # running average, W

    @property
    def count(self):
        return len(self.config.links)

    def reset(self):
        """Let go from a raised, bent pose, with the power left as it was."""
        powered = self.sim.circuit.powered if self.sim and self.sim.circuit else True
        self.sim = Pendulum(self.config, theta=[2.0 - 0.5 * i for i in range(self.count)])
        if self.sim.circuit:
            self.sim.circuit.powered = powered
        self.coil_power = 0.0

    def set_count(self, value):
        n = int(round(value))
        if n == self.count:
            return
        self.config.links = self.all_links[:n]
        grow = max(0, n - len(self.sim.theta))
        self.sim.theta = np.pad(self.sim.theta, (0, grow), "edge")[:n]
        self.sim.omega = np.pad(self.sim.omega, (0, grow), "edge")[:n]
        self.sim.configure(self.config)
        self.build_sliders()

    def build_sliders(self):
        motor, pct = self.config.motor, lambda v: f"{v * 100:.1f}%"
        self.groups = [
            ("Hand / motor (left click)", [
                attr_slider("Stall torque", 0.05, 2.0, motor, "stall_torque", lambda v: f"{v:.2f} N·m", 0.01),
                attr_slider("Max speed", 5, 300, motor, "max_rpm", lambda v: f"{v:.0f} rpm", 5),
            ]),
            ("Structure", [
                attr_slider("Friction", 0, 5e-4, self.config, "joint_friction", lambda v: f"{v * 1000:.2f} mN·m·s", 1e-5),
                attr_slider("Air drag", 0, 3, self.config, "drag_coefficient", lambda v: f"Cd {v:.1f}", 0.1),
                Slider("Links", 1, MAX_LINKS, lambda: self.count, self.set_count, lambda v: str(v), 1),
            ]),
        ]
        for i, link in enumerate(self.config.links):
            sliders = [
                attr_slider("Length", MIN_LENGTH, MAX_LENGTH, link, "length", lambda v: f"{v * 100:.0f} cm", 0.01),
                attr_slider("Parent pin", 0, 1, link, "parent_pin", pct, 0.005),
            ]
            if i < self.count - 1:
                sliders.append(attr_slider("Child pin", 0, 1, link, "child_pin", pct, 0.005))
            for label, name in (("Tail weight", "tail_weight"), ("Head weight", "head_weight")):
                sliders.append(attr_slider(label, 0, 0.15, link, name, lambda v: f"{v * 1e3:.0f} g", 0.001))
            self.groups.append((f"Link {i + 1}", sliders))

        coil = self.config.coil
        fit = [Slider("Installed", 0, 1, lambda: int(coil.installed), self.set_installed,
                      lambda v: "yes" if v else "no", 1)]
        if coil.installed:
            fit += [
                Slider("Magnet end", 0, 1, lambda: int(coil.at_head),
                       lambda v: setattr(coil, "at_head", v > 0.5),
                       lambda v: "head" if v else "tail", 1),
                mm_slider("Gap", 1, 30, coil, "gap"),
                Slider("Coil angle", -180, 180, lambda: np.degrees(coil.angle),
                       lambda v: setattr(coil, "angle", float(np.radians(v))), lambda v: f"{v:.0f}°", 1),
            ]
        self.coil_groups = [("Coil drive", fit)]
        if coil.installed:
            self.coil_groups += [
                ("Magnet (N42)" if coil.remanence == 1.3 else f"Magnet ({coil.remanence:.2f} T)", [
                    mm_slider("Diameter", 3, 20, coil, "magnet_diameter"),
                    mm_slider("Length", 2, 40, coil, "magnet_length"),
                ]),
                ("Winding", [
                    mm_slider("Inner dia.", 2, 40, coil, "inner_diameter"),
                    Slider("Outer dia.", 5, 80, lambda: coil.outer_diameter * 1e3,
                           lambda v: setattr(coil, "outer_diameter", v / 1e3), lambda v: f"{v:.1f} mm", 0.5),
                    mm_slider("Height", 2, 50, coil, "height"),
                    mm_slider("Wire dia.", 0.1, 1.0, coil, "wire_diameter", 0.01, 2),
                ]),
                ("Driver", [
                    attr_slider("Supply", 1, 24, coil, "voltage", lambda v: f"{v:.1f} V", 0.1),
                    Slider("Pulse", 1, 150, lambda: coil.pulse * 1e3,
                           lambda v: setattr(coil, "pulse", v / 1e3), lambda v: f"{v:.0f} ms", 1),
                    Slider("Start pulse", 0, 500, lambda: coil.start_pulse * 1e3,
                           lambda v: setattr(coil, "start_pulse", v / 1e3), lambda v: f"{v:.0f} ms", 10),
                    attr_slider("Push below", 0, 200, coil, "max_rpm", lambda v: f"{v:.0f} rpm", 1),
                    attr_slider("Resume below", 0, 200, coil, "resume_rpm",
                                lambda v: f"{v:.0f} rpm" if v < coil.max_rpm else "always", 1),
                ]),
            ]

    def set_installed(self, value):
        installed = value > 0.5
        if installed != self.config.coil.installed:
            self.config.coil.installed = installed
            self.build_sliders()

    # --- geometry -----------------------------------------------------------

    def view(self):
        """Pixel position of the base joint, and pixels per metre."""
        w, h = self.screen.get_size()
        w = max(w - PANEL - COIL_PANEL, 100)
        reach = inner = 0.0  # furthest any link can get from the base
        for link in self.config.links:
            reach = max(reach, inner + link.length * max(link.parent_pin, 1 - link.parent_pin))
            inner += abs(link.child_pin - link.parent_pin) * link.length
        coil = self.config.coil
        if coil.installed:
            reach = max(reach, self.tip_radius() + coil.gap + coil.height)
        scale = 0.46 * min(w, h) / (reach + LINK_WIDTH)
        return np.array([PANEL + w / 2, h / 2]), scale

    def tip_radius(self):
        link = self.config.links[0]
        return link.length * (1 - link.parent_pin if self.config.coil.at_head else link.parent_pin)

    def mouse_angle(self):
        """Cursor's angle around the base joint, in the simulator's convention."""
        d = np.array(pygame.mouse.get_pos()) - self.view()[0]
        return float(np.arctan2(-d[0], -d[1]))

    # --- input and simulation -----------------------------------------------

    def save(self):
        self.config.save(DEFAULT_SAVE)
        self.message, self.message_time = f"Saved {DEFAULT_SAVE.name}", 2.0

    def handle(self, event):
        """Returns False when the app should quit."""
        if event.type == pygame.QUIT:
            return False
        if event.type == pygame.KEYDOWN:
            if event.key == pygame.K_ESCAPE:
                return False
            if event.key == pygame.K_SPACE:
                self.paused = not self.paused
            elif event.key == pygame.K_r:
                self.reset()
            elif event.key == pygame.K_s:
                self.save()
            elif event.key == pygame.K_h:
                self.sim.hang()
            elif event.key == pygame.K_c and self.sim.circuit:
                self.sim.circuit.powered = not self.sim.circuit.powered
        elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
            if PANEL <= event.pos[0] < self.screen.get_width() - COIL_PANEL:
                self.energized = True
            else:
                for _, sliders in self.groups + self.coil_groups:
                    for s in sliders:
                        if s.rect.inflate(16, 4).collidepoint(event.pos):
                            self.dragging = s
                self.drag(event.pos[0])
        elif event.type == pygame.MOUSEWHEEL and pygame.mouse.get_pos()[0] < PANEL:
            self.scroll -= 40 * event.y  # clamped when drawn
        elif event.type == pygame.MOUSEMOTION:
            self.drag(event.pos[0])
        elif event.type == pygame.MOUSEBUTTONUP and event.button == 1:
            self.energized, self.dragging = False, None
        elif event.type == pygame.WINDOWFOCUSLOST:
            self.energized, self.dragging = False, None
        return True

    def drag(self, x):
        if self.dragging:
            self.dragging.drag(x)
            coil = self.config.coil  # keep the winding physically possible
            coil.outer_diameter = max(coil.outer_diameter, coil.inner_diameter + 4.5 * coil.wire_diameter)
            coil.height = max(coil.height, 2.5 * coil.wire_diameter)
            for i, link in enumerate(self.config.links):
                link.fit_weights(self.config.magnet_in(i))
            self.sim.configure(self.config)

    def update(self, elapsed):
        self.message_time -= elapsed
        target = self.mouse_angle() if self.energized else None
        if not self.paused:
            self.accumulator += min(elapsed, MAX_FRAME)
        rated = self.config.motor.rated_voltage
        while self.accumulator >= DT:
            self.accumulator -= DT
            self.voltage = None if target is None else pointing_voltage(
                target, self.sim.theta[0], rated)
            used = self.sim.circuit.supply_energy if self.sim.circuit else 0.0
            self.sim.step(self.voltage, DT)
            if self.sim.circuit:
                power = (self.sim.circuit.supply_energy - used) / DT
                self.coil_power += (power - self.coil_power) * DT / 10  # 10 s average

    # --- drawing ------------------------------------------------------------

    def polygon(self, points, color):
        pts = [(int(round(x)), int(round(y))) for x, y in points]
        pygame.gfxdraw.filled_polygon(self.screen, pts, color)
        pygame.gfxdraw.aapolygon(self.screen, pts, color)

    def disc(self, centre, radius, color):
        x, y, r = int(round(centre[0])), int(round(centre[1])), max(int(radius), 1)
        pygame.gfxdraw.filled_circle(self.screen, x, y, r, color)
        pygame.gfxdraw.aacircle(self.screen, x, y, r, color)

    def draw_scene(self):
        w, h = self.screen.get_size()
        base, scale = self.view()
        half = LINK_WIDTH / 2 * scale
        self.screen.fill(WALL)
        pygame.draw.rect(self.screen, POST, (base[0] - half * 0.8, base[1], half * 1.6, h - base[1]))
        self.disc(base, half * 1.5, POST)

        if self.energized:
            pygame.draw.aaline(self.screen, ACCENT, base, pygame.mouse.get_pos())

        joints = base + self.sim.joints() * (scale, -scale)
        for i, (link, th, pin) in enumerate(zip(self.config.links, self.sim.theta, joints)):
            along = np.array([-np.sin(th), -np.cos(th)])  # screen y points down
            across = np.array([-along[1], along[0]])
            tail = pin - along * link.parent_pin * link.length * scale
            head = tail + along * link.length * scale
            color = WOODS[i]
            dark = tuple(int(c * 0.88) for c in color)
            self.polygon([tail + across * half, head + across * half,
                          head - across * half, tail - across * half], color)
            for k in (-0.5, 0.05, 0.55):  # grain
                inset = along * half * (0.5 + abs(k))
                pygame.draw.aaline(self.screen, dark, tail + inset + across * half * k,
                                   head - inset + across * half * k)
            for start, end in link.weight_spans(self.config.magnet_in(i)):
                if end - start > 1e-6:
                    a, b = tail + along * start * scale, tail + along * end * scale
                    side = across * half * 0.8
                    self.polygon([a + side, b + side, b - side, a - side], BRASS)
            if i == 0 and self.config.coil.installed:
                self.draw_coil_and_magnet(base, scale, along, across)
        for pin in joints:
            self.disc(pin, half * 0.45, (70, 46, 30))
            self.disc(pin, half * 0.28, (226, 196, 150))

    def draw_coil_and_magnet(self, base, scale, along, across):
        coil, tip = self.config.coil, self.tip_radius()

        def box(near, far, left, right, along, across, color):
            self.polygon([base + (along * r + across * s) * scale
                          for r, s in ((near, left), (far, left), (far, right), (near, right))], color)

        sign = 1 if coil.at_head else -1
        r = coil.magnet_diameter / 2
        box(tip - coil.magnet_length, tip, -r, r, along * sign, across, STEEL)
        out = np.array([np.sin(coil.angle), np.cos(coil.angle)])  # screen y points down
        side = np.array([-out[1], out[0]])
        full = coil.voltage / self.sim.circuit.R
        glow = np.clip(self.sim.circuit.current / full, 0, 1)
        color = tuple(int(a + (b - a) * glow) for a, b in zip(COPPER, COPPER_HOT))
        near, far = tip + coil.gap, tip + coil.gap + coil.height
        r_in, r_out = coil.inner_diameter / 2, coil.outer_diameter / 2
        box(near, far, -r_out, -r_in, out, side, color)
        box(near, far, r_in, r_out, out, side, color)

    def draw_panel(self):
        h = self.screen.get_height()
        pygame.draw.rect(self.screen, PANEL_BG, (0, 0, PANEL, h))
        self.scroll = int(np.clip(self.scroll, 0, max(0, self.panel_height - h)))
        x, y, w = 16, 12 - self.scroll, PANEL - 32
        periods, couplings = self.sim.natural_periods(), self.sim.couplings()
        hold = self.sim.G * GRAVITY
        for title, sliders in self.groups:
            self.screen.blit(self.bold.render(title, True, INK), (x, y))
            if title.startswith("Link "):
                mass = self.sim.mass[int(title[5:]) - 1]  # includes the magnet
                side = self.font.render(
                    f"{mass * 1000:.0f} g, gravity {hold[int(title[5:]) - 1] * 1000:+.0f} mN·m", True, MUTED)
                self.screen.blit(side, (x + w - side.get_width(), y))
            y += 21
            for s in sliders:
                s.draw(self.screen, self.font, x, y, w)
                y += 21
            if title.startswith("Link "):
                i = int(title[5:]) - 1
                period = f"{periods[i]:.2f} s" if periods[i] < 60 else "balanced"
                self.screen.blit(self.font.render(f"Period {period}", True, INK), (x, y))
                if i < self.count - 1:
                    text = self.font.render(f"coupling to next {couplings[i]:.2f}", True, INK)
                    self.screen.blit(text, (x + w - text.get_width(), y))
                y += 21
            y += 7
        status = self.message if self.message_time > 0 else "Paused" if self.paused else ""
        self.panel_height = y + self.scroll + 110
        y = max(y, h - 110)
        for text, color in [(status, ACCENT), ("Hold left click: link 1 follows the cursor", MUTED),
                            ("Space: pause   R: reset   H: hang at rest", MUTED),
                            ("C: coil power   S: save", MUTED)]:
            self.screen.blit(self.font.render(text, True, color), (x, y))
            y += 22

    def draw_rows(self, rows, x, y, w):
        for name, value in rows:
            text = self.font.render(value, True, INK)
            self.screen.blit(self.font.render(name, True, MUTED), (x, y))
            self.screen.blit(text, (x + w - text.get_width(), y))
            y += 19
        return y

    def draw_readout(self):
        left = self.screen.get_width() - COIL_PANEL
        pygame.draw.rect(self.screen, PANEL_BG, (left, 0, COIL_PANEL, self.screen.get_height()))
        x, y, w = left + 16, 12, COIL_PANEL - 32
        for title, sliders in self.coil_groups:
            self.screen.blit(self.bold.render(title, True, INK), (x, y))
            y += 21
            for s in sliders:
                s.draw(self.screen, self.font, x, y, w)
                y += 21
            y += 7

        motor, coil, circuit = self.config.motor, self.config.coil, self.sim.circuit
        if circuit:
            self.screen.blit(self.bold.render("Coil as built", True, INK), (x, y))
            peak = coil.voltage / circuit.R
            y = self.draw_rows([
                ("Turns, wire", f"{coil.winding_turns}, {coil.wire_length:.0f} m"),
                ("Resistance, inductance", f"{circuit.R:.1f} Ω, {circuit.L * 1e3:.0f} mH"),
                ("Full current, peak push", f"{peak:.2f} A, {peak * np.abs(circuit.slope_table).max() * 1e3:.0f} mN·m"),
            ], x, y + 21, w) + 7
            self.screen.blit(self.bold.render("Live", True, INK), (x, y))
            y = self.draw_rows([
                ("Coil", f"{circuit.current:.2f} A" if circuit.powered else "supply off"),
                ("Pushes", f"{circuit.pushes}"),
                ("Average power (10 s)", f"{self.coil_power * 1e3:.0f} mW"),
            ], x, y + 21, w)
        else:
            self.screen.blit(self.bold.render("Live", True, INK), (x, y))
            y += 21
        current = self.sim.motor_current(self.voltage)
        self.draw_rows([
            ("Link 1 speed", f"{self.sim.omega[0] * 60 / (2 * np.pi):+.0f} rpm"),
            ("Hand / motor", "off" if self.voltage is None else f"{motor.k * current * 1e3:+.0f} mN·m"),
        ], x, y, w)

    def draw(self):
        self.draw_scene()
        self.draw_panel()
        self.draw_readout()
        pygame.display.flip()

    def run(self):
        clock = pygame.time.Clock()
        while all([self.handle(e) for e in pygame.event.get()]):
            self.update(clock.tick(60) / 1000)
            self.draw()
        pygame.quit()


if __name__ == "__main__":
    if len(sys.argv) > 2:
        sys.exit("usage: python app.py [config.json]")
    App(Config.load(sys.argv[1]) if len(sys.argv) == 2 else demo_config()).run()
