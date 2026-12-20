"""Interactive N-link pendulum. Run `python app.py`, or `python app.py my_config.json`.

Hold the left mouse button to power the base motor: link 1 chases the cursor.
"""

import sys
from pathlib import Path

import numpy as np
import pygame
import pygame.gfxdraw

from physics import (
    GRAVITY, LINK_WIDTH, MAX_LENGTH, MAX_LINKS, MIN_LENGTH,
    Config, Link, Pendulum, pointing_voltage,
)

DT = 1e-3
MAX_FRAME = 0.05  # s; if the computer stalls, slow down rather than jump ahead
PANEL = 300
DEFAULT_SAVE = Path(__file__).with_name("config.json")

WALL, PANEL_BG = (238, 234, 226), (250, 248, 244)
INK, MUTED, TRACK, ACCENT = (52, 44, 38), (128, 118, 108), (218, 210, 198), (176, 92, 40)
WOODS = [(150, 98, 60), (196, 148, 98), (120, 74, 48), (214, 176, 128), (168, 112, 72)]
POST = (104, 78, 58)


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


class App:
    def __init__(self, config, size=(1200, 800)):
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
        self.build_sliders()
        self.reset()

    @property
    def count(self):
        return len(self.config.links)

    def reset(self):
        """Nearly upright, with a slight zigzag so it doesn't balance forever."""
        self.sim = Pendulum(self.config, theta=[0.04 * (-1) ** i for i in range(self.count)])
        self.energy_used = 0.0

    def set_count(self, value):
        n = int(round(value))
        if n == self.count:
            return
        self.config.links = self.all_links[:n]
        grow = max(0, n - len(self.sim.theta))
        self.sim = Pendulum(self.config, np.pad(self.sim.theta, (0, grow), "edge")[:n],
                            np.pad(self.sim.omega, (0, grow), "edge")[:n])
        self.build_sliders()

    def build_sliders(self):
        motor, pct = self.config.motor, lambda v: f"{v * 100:.0f}%"
        self.groups = [
            ("Motor and joints", [
                attr_slider("Stall torque", 0.05, 2.0, motor, "stall_torque", lambda v: f"{v:.2f} N·m", 0.01),
                attr_slider("Max speed", 5, 300, motor, "max_rpm", lambda v: f"{v:.0f} rpm", 5),
                attr_slider("Friction", 0, 5e-3, self.config, "joint_friction", lambda v: f"{v * 1000:.1f} mN·m·s", 1e-4),
            ]),
            ("Structure", [
                Slider("Links", 1, MAX_LINKS, lambda: self.count, self.set_count, lambda v: str(v), 1),
            ]),
        ]
        for i, link in enumerate(self.config.links):
            sliders = [
                attr_slider("Length", MIN_LENGTH, MAX_LENGTH, link, "length", lambda v: f"{v * 100:.0f} cm", 0.01),
                attr_slider("Parent pin", 0, 1, link, "parent_pin", pct, 0.01),
            ]
            if i < self.count - 1:
                sliders.append(attr_slider("Child pin", 0, 1, link, "child_pin", pct, 0.01))
            self.groups.append((f"Link {i + 1}", sliders))

    # --- geometry -----------------------------------------------------------

    def view(self):
        """Pixel position of the base joint, and pixels per metre."""
        w, h = self.screen.get_size()
        w = max(w - PANEL, 100)
        reach = inner = 0.0  # furthest any link can get from the base
        for link in self.config.links:
            reach = max(reach, inner + link.length * max(link.parent_pin, 1 - link.parent_pin))
            inner += abs(link.child_pin - link.parent_pin) * link.length
        scale = 0.46 * min(w, h) / (reach + LINK_WIDTH)
        return np.array([PANEL + w / 2, h / 2]), scale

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
        elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
            if event.pos[0] >= PANEL:
                self.energized = True
            else:
                for _, sliders in self.groups:
                    for s in sliders:
                        if s.rect.inflate(16, 4).collidepoint(event.pos):
                            self.dragging = s
                self.drag(event.pos[0])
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
            self.sim.step(self.voltage, DT)
            if self.voltage is not None:
                self.energy_used += self.voltage * self.sim.motor_current(self.voltage) * DT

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
        for pin in joints:
            self.disc(pin, half * 0.45, (70, 46, 30))
            self.disc(pin, half * 0.28, (226, 196, 150))

    def draw_panel(self):
        h = self.screen.get_height()
        pygame.draw.rect(self.screen, PANEL_BG, (0, 0, PANEL, h))
        x, y, w = 16, 12, PANEL - 32
        hold = self.sim.G * GRAVITY
        for title, sliders in self.groups:
            self.screen.blit(self.bold.render(title, True, INK), (x, y))
            if title.startswith("Link "):
                mass = self.config.links[int(title[5:]) - 1].mass
                side = self.font.render(
                    f"{mass * 1000:.0f} g, gravity {hold[int(title[5:]) - 1] * 1000:+.0f} mN·m", True, MUTED)
                self.screen.blit(side, (x + w - side.get_width(), y))
            y += 21
            for s in sliders:
                s.draw(self.screen, self.font, x, y, w)
                y += 21
            y += 7
        status = self.message if self.message_time > 0 else "Paused" if self.paused else ""
        y = max(y, h - 88)
        for text, color in [(status, ACCENT), ("Hold left click: link 1 follows the cursor", MUTED),
                            ("Space: pause    R: reset    S: save", MUTED)]:
            self.screen.blit(self.font.render(text, True, color), (x, y))
            y += 22

    def draw_readout(self):
        motor = self.config.motor
        current = self.sim.motor_current(self.voltage)
        volts = self.voltage or 0.0
        lines = [
            ("Motor", f"{volts:+.1f} V  {current:+.2f} A" if self.voltage is not None else "off (coasting)"),
            ("Torque", f"{motor.k * current:+.3f} N·m"),
            ("Speed", f"{self.sim.omega[0] * 60 / (2 * np.pi):+.0f} rpm"),
            ("Power", f"{volts * current:+.2f} W"),
            ("Energy used", f"{self.energy_used:.1f} J"),
            ("Max to hold", f"{GRAVITY * abs(self.sim.G[0]):.3f} N·m"),
        ]
        x, y = self.screen.get_width() - 230, 12
        for name, value in lines:
            self.screen.blit(self.font.render(name, True, MUTED), (x, y))
            self.screen.blit(self.font.render(value, True, INK), (x + 112, y))
            y += 20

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
    App(Config.load(sys.argv[1]) if len(sys.argv) == 2 else Config()).run()
