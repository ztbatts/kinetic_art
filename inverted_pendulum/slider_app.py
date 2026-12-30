"""Interactive sliding-mass pendulum. Run `python slider_app.py [my_design.json]`.

No pin is driven: a brass slug slides along one link and the swing responds, as a
swing does to a child standing up and squatting. Move the slug with the arrow keys,
or hold the left mouse button and move the mouse left and right, or press P to let
the auto pump do it. U runs the swing-up policy (swingup.py).

`python slider_app.py --built [pin]` loads the machine drawn in ../cad instead, with
link 2 hung `pin` mm from its middle (0, 10, 20 or 30; default 30).
"""

from collections import deque
from dataclasses import asdict
import sys
from pathlib import Path

import numpy as np
import pygame

from app import (
    ACCENT, BRASS, INK, MUTED, PANEL_BG, POST, TRACK, WALL, WOODS,
    Slider, attr_slider, mm_slider,
)
import app
from physics import LINK_WIDTH, MAX_LENGTH, MIN_LENGTH, Link
from slider import (
    DRIVES, END_MARGIN, MAX_LINKS, SLUG_WIDTH, Pump, SlidingConfig, SlidingPendulum, servo_voltage,
)
from swingup import SwingUp

DT = 2e-3  # 500 Hz, like a small microcontroller running the actuator
MAX_FRAME = 0.05
PANEL, RIGHT_PANEL = 300, 300
FADER_HEIGHT = 54  # strip along the bottom of the scene for mouse control
TRAIL_SECONDS = 4.0
DEFAULT_SAVE = Path(__file__).with_name("slider_config.json")
GROOVE = (92, 62, 40)


class SliderApp(app.App):
    """Reuses the drawing helpers of the first app; everything else is new."""

    title = "Sliding-mass pendulum"
    save_path = DEFAULT_SAVE
    first_link = 1  # number of the first swinging link
    squash = 1.0  # vertical foreshortening of the mechanism on screen
    help_lines = [
        "← / →: push the slug toward tail / head",
        "Hold left click: mouse moves the slug",
        "P: auto pump   F: free slug   M: mouse mode",
        "U: swing link 1 up to the top",
        "Space: pause   R: reset   H: hang   T: trail",
        "S: save",
    ]

    def __init__(self, config, size=(1360, 760)):
        pygame.init()
        self.screen = pygame.display.set_mode(size, pygame.RESIZABLE)
        pygame.display.set_caption(self.title)
        self.font = pygame.font.SysFont("segoeui,helveticaneue,arial", 14)
        self.bold = pygame.font.SysFont("segoeui,helveticaneue,arial", 14, bold=True)
        self.config = config
        self.all_links = config.links + [Link(0.20) for _ in range(MAX_LINKS - len(config.links))]
        self.dragging = None
        self.mouse_down = False
        self.grab_mode = False  # mouse: False = left-right fader, True = drag the slug itself
        self.free_when_idle = False
        self.pumping = False
        self.swing = None  # the swing-up policy, while it is on
        self.trail_on = True
        self.paused = False
        self.accumulator = 0.0
        self.voltage = None
        self.hold = None
        self.target = None
        self.source = "holding"
        self.message, self.message_time = "", 0.0
        self.scroll = self.right_scroll = 0
        self.panel_height = self.right_height = 0
        self.sim = None
        self.pump = Pump()
        self.trail = deque(maxlen=int(TRAIL_SECONDS / DT / 5))
        self.power = 0.0
        self.build_sliders()
        self.reset()

    @property
    def count(self):
        return len(self.config.links)

    # --- setup ----------------------------------------------------------------

    def make_sim(self):
        return SlidingPendulum(self.config)

    def step_sim(self):
        self.sim.step(self.voltage, DT)

    def reset(self):
        """Hang at rest, then give the first link a small push to pump from."""
        self.sim = self.make_sim()
        self.sim.hang()
        self.sim.theta[0] += 0.3
        self.after_jump()

    def after_jump(self):
        self.hold = self.sim.s
        self.pump = Pump()
        if self.swing:
            self.swing = self.make_swing()
        self.trail.clear()
        self.power = 0.0

    def make_swing(self):
        try:
            return SwingUp(self.sim)
        except ValueError as e:
            self.message, self.message_time = str(e).capitalize(), 3.0

    def set_count(self, value):
        n = int(round(value))
        if n == self.count:
            return
        self.config.links = self.all_links[:n]
        self.config.host = min(self.config.host, n - 1)
        grow = max(0, n - len(self.sim.theta))
        self.sim.theta = np.pad(self.sim.theta, (0, grow), "edge")[:n]
        self.sim.omega = np.pad(self.sim.omega, (0, grow), "edge")[:n]
        self.sim.configure(self.config)
        self.after_jump()
        self.build_sliders()

    def set_host(self, value):
        host = int(round(value)) - self.first_link
        if host != self.config.host:
            self.config.host = host
            self.sim.s = None
            self.sim.configure(self.config)
            self.sim.s = (self.sim.lo + self.sim.hi) / 2
            self.after_jump()
            self.build_sliders()

    def build_sliders(self):
        pct = lambda v: f"{v * 100:.1f}%"
        cfg, slug, act = self.config, self.config.slug, self.config.actuator
        self.groups = [("Structure", [
            attr_slider("Friction", 0, 5e-4, cfg, "joint_friction", lambda v: f"{v * 1000:.2f} mN·m·s", 1e-5),
            attr_slider("Air drag", 0, 3, cfg, "drag_coefficient", lambda v: f"Cd {v:.1f}", 0.1),
            Slider("Links", 1, MAX_LINKS, lambda: self.count, self.set_count, str, 1),
            Slider("Slug on link", self.first_link, self.first_link - 1 + max(self.count, 1.001),
                   lambda: cfg.host + self.first_link, self.set_host,
                   lambda v: str(int(v)), 1),
        ])]
        for i, link in enumerate(cfg.links):
            sliders = [
                attr_slider("Length", MIN_LENGTH, MAX_LENGTH, link, "length", lambda v: f"{v * 100:.0f} cm", 0.01),
                attr_slider("Parent pin", 0, 1, link, "parent_pin", pct, 0.005),
            ]
            if i < self.count - 1:
                sliders.append(attr_slider("Child pin", 0, 1, link, "child_pin", pct, 0.005))
            for label, name in (("Tail weight", "tail_weight"), ("Head weight", "head_weight")):
                sliders.append(attr_slider(label, 0, 0.15, link, name, lambda v: f"{v * 1e3:.0f} g", 0.001))
            self.groups.append((f"Link {i + self.first_link}", sliders))

        self.right_groups = [
            ("Slug (brass)", [
                Slider("Mass", 5, 200, lambda: slug.mass * 1e3,
                       lambda v: setattr(slug, "mass", v / 1e3), lambda v: f"{v:.0f} g", 1),
                attr_slider("Track start", 0, 1, slug, "track_start", pct, 0.005),
                attr_slider("Track end", 0, 1, slug, "track_end", pct, 0.005),
                mm_slider("Track offset", -60, 60, slug, "offset", 1, 0),
                attr_slider("Track friction", 0, 2, cfg, "track_friction", lambda v: f"{v:.2f} N·s/m", 0.01),
            ]),
            ("Drive", [
                Slider("Preset", 0, len(DRIVES) - 1, self.drive_index, self.set_drive,
                       lambda v: self.drive_name(), 1),
                attr_slider("Voltage", 1, 24, act, "rated_voltage", lambda v: f"{v:.1f} V", 0.1),
                Slider("Stall torque", 1, 500, lambda: act.stall_torque * 1e3,
                       lambda v: setattr(act, "stall_torque", v / 1e3), lambda v: f"{v:.0f} mN·m", 1),
                attr_slider("No-load speed", 10, 5000, act, "max_rpm", lambda v: f"{v:.0f} rpm", 10),
                attr_slider("Gear ratio", 1, 300, act, "gear_ratio", lambda v: f"{v:.0f}:1", 1),
                Slider("Rotor inertia", 0, 1, lambda: act.rotor_inertia * 1e7,
                       lambda v: setattr(act, "rotor_inertia", v / 1e7), lambda v: f"{v:.2f} g·cm²", 0.01),
                Slider("Travel per rev", 0.2, 40, lambda: act.travel_per_rev * 1e3,
                       lambda v: setattr(act, "travel_per_rev", v / 1e3), lambda v: f"{v:.1f} mm", 0.1),
                attr_slider("Efficiency", 0.05, 1, act, "efficiency", lambda v: f"{v:.2f}", 0.01),
                attr_slider("Backdrive eff.", -2, 1, act, "backdrive_efficiency",
                            lambda v: f"{v:.2f}" + (" (locks)" if v <= 0 else ""), 0.01),
                attr_slider("Preload drag", 0, 2, act, "preload_friction", lambda v: f"{v:.2f} N", 0.01),
            ]),
            ("Auto pump (P)", [
                Slider("Stop above", 1, 1000, lambda: cfg.pump_energy * 1e3,
                       lambda v: setattr(cfg, "pump_energy", v / 1e3), lambda v: f"{v:.0f} mJ", 1),
            ]),
        ]

    def drive_index(self):
        values = asdict(self.config.actuator)
        for i, drive in enumerate(DRIVES.values()):
            if asdict(drive) == values:
                self.last_drive = i
        return getattr(self, "last_drive", 1)

    def drive_name(self):
        values = asdict(self.config.actuator)
        matches = [n for n, d in DRIVES.items() if asdict(d) == values]
        return matches[0] if matches else "custom"

    def set_drive(self, value):
        drive = list(DRIVES.values())[int(round(value))]
        for name, v in asdict(drive).items():
            setattr(self.config.actuator, name, v)
        self.last_drive = int(round(value))

    # --- geometry -------------------------------------------------------------

    def scene_rect(self):
        w, h = self.screen.get_size()
        return pygame.Rect(PANEL, 0, max(w - PANEL - RIGHT_PANEL, 100), h)

    def view(self):
        """Pixel position of the base pin, and pixels per metre."""
        scene = self.scene_rect()
        reach = inner = 0.0
        for link in self.config.links:
            reach = max(reach, inner + link.length * max(link.parent_pin, 1 - link.parent_pin))
            inner += abs(link.child_pin - link.parent_pin) * link.length
        reach += abs(self.config.slug.offset)
        usable = min(scene.w, scene.h - 2 * FADER_HEIGHT)
        scale = 0.46 * usable / (reach + LINK_WIDTH)
        return np.array([scene.centerx, (scene.h - FADER_HEIGHT) / 2]), scale

    def fader_rect(self):
        scene = self.scene_rect()
        return pygame.Rect(scene.x + 40, scene.bottom - FADER_HEIGHT + 14, scene.w - 80, 16)

    def mouse_target(self):
        """Where the mouse asks the slug to go."""
        sim, (mx, my) = self.sim, pygame.mouse.get_pos()
        if self.grab_mode:
            base, scale = self.view()
            cursor = np.array([mx - base[0], (base[1] - my) / self.squash]) / scale
            th = sim.theta[sim.host]
            margin = min(END_MARGIN, (sim.hi - sim.lo) / 4)
            return float(np.clip((cursor - sim.joints()[sim.host]) @ (-np.sin(th), np.cos(th)),
                                 sim.lo + margin, sim.hi - margin))
        f = self.fader_rect()
        frac = np.clip((mx - f.x) / f.w, 0, 1)
        margin = min(END_MARGIN, (sim.hi - sim.lo) / 4)
        return float(sim.lo + margin + frac * (sim.hi - sim.lo - 2 * margin))

    # --- input and simulation -------------------------------------------------

    def save(self):
        self.config.save(self.save_path)
        self.message, self.message_time = f"Saved {self.save_path.name}", 2.0

    def handle(self, event):
        if event.type == pygame.QUIT:
            return False
        if event.type == pygame.KEYDOWN:
            key = event.key
            if key == pygame.K_ESCAPE:
                return False
            if key == pygame.K_SPACE:
                self.paused = not self.paused
            elif key == pygame.K_r:
                self.reset()
            elif key == pygame.K_h:
                self.sim.hang()
                self.after_jump()
            elif key == pygame.K_s:
                self.save()
            elif key == pygame.K_p:
                self.pumping = not self.pumping
                self.swing = None
                self.pump = Pump()
            elif key == pygame.K_u:
                self.swing = None if self.swing else self.make_swing()
                self.pumping = False
            elif key == pygame.K_f:
                self.free_when_idle = not self.free_when_idle
            elif key == pygame.K_m:
                self.grab_mode = not self.grab_mode
            elif key == pygame.K_t:
                self.trail_on = not self.trail_on
                self.trail.clear()
        elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
            if self.scene_rect().collidepoint(event.pos):
                self.mouse_down = True
            else:
                for _, sliders in self.groups + self.right_groups:
                    for s in sliders:
                        if s.rect.inflate(16, 4).collidepoint(event.pos):
                            self.dragging = s
                self.drag(event.pos[0])
        elif event.type == pygame.MOUSEWHEEL:
            if pygame.mouse.get_pos()[0] < PANEL:
                self.scroll -= 40 * event.y
            elif pygame.mouse.get_pos()[0] >= self.screen.get_width() - RIGHT_PANEL:
                self.right_scroll -= 40 * event.y
        elif event.type == pygame.MOUSEMOTION:
            self.drag(event.pos[0])
        elif event.type == pygame.MOUSEBUTTONUP and event.button == 1:
            if self.mouse_down:
                self.hold = self.sim.s
            self.mouse_down, self.dragging = False, None
        elif event.type == pygame.WINDOWFOCUSLOST:
            self.mouse_down, self.dragging = False, None
        return True

    def drag(self, x):
        """Move a slider, refusing settings that cannot be built."""
        if not self.dragging:
            return
        before = self.dragging.get()
        self.dragging.drag(x)
        try:
            self.sim.configure(self.config)
        except ValueError as e:
            self.dragging.set(before)
            self.sim.configure(self.config)
            self.message, self.message_time = str(e).capitalize(), 2.0

    def keys(self):
        """-1, 0 or +1 from the arrow keys (or A/D)."""
        pressed = pygame.key.get_pressed()
        return ((pressed[pygame.K_RIGHT] or pressed[pygame.K_d])
                - (pressed[pygame.K_LEFT] or pressed[pygame.K_a]))

    def update(self, elapsed):
        self.message_time -= elapsed
        if not self.paused:
            self.accumulator += min(elapsed, MAX_FRAME)
        rated, sim = self.config.actuator.rated_voltage, self.sim
        direction = self.keys()
        mouse = self.mouse_target() if self.mouse_down else None
        steps = 0
        while self.accumulator >= DT:
            self.accumulator -= DT
            pump_target = self.pump.target(sim, DT) if self.pumping else None
            if self.swing:
                pump_target = self.swing.target(sim)
            if direction:
                self.source, self.target = "arrow keys", None
                self.voltage = rated * direction
                self.hold = sim.s
            else:
                if mouse is not None:
                    self.source, self.target = "mouse", mouse
                elif pump_target is not None:
                    self.source = f"swing-up ({self.swing.mode})" if self.swing else "auto pump"
                    self.target = pump_target
                elif self.free_when_idle:
                    self.source, self.target = "free", None
                else:
                    self.source = "auto pump (enough energy)" if self.pumping else "holding"
                    self.target = self.hold
                if mouse is not None or pump_target is not None:
                    self.hold = self.target
                self.voltage = None if self.target is None else servo_voltage(self.target, sim.s, rated)
            used = sim.supply_energy
            self.step_sim()
            self.power += ((sim.supply_energy - used) / DT - self.power) * DT / 10
            steps += 1
            if self.trail_on and steps % 5 == 0:
                self.trail.append(self.tip())

    def tip(self):
        sim, link = self.sim, self.config.links[-1]
        th = sim.theta[-1]
        return sim.joints()[-1] + (1 - link.parent_pin) * link.length * np.array([-np.sin(th), np.cos(th)])

    # --- drawing --------------------------------------------------------------

    def draw_base(self, scene, base, scale):
        half = LINK_WIDTH / 2 * scale
        pygame.draw.rect(self.screen, POST, (base[0] - half * 0.8, base[1], half * 1.6,
                                             scene.bottom - FADER_HEIGHT - base[1]))
        self.disc(base, half * 1.5, POST)

    def draw_scene(self):
        scene = self.scene_rect()
        base, scale = self.view()
        half = LINK_WIDTH / 2 * scale
        self.screen.fill(WALL)
        self.draw_base(scene, base, scale)
        to_px = lambda p: base + np.asarray(p) * (scale, -scale * self.squash)

        if len(self.trail) > 1:
            points = [to_px(p) for p in self.trail]
            for k in range(1, len(points)):
                fade = k / len(points)
                color = tuple(int(w + (a - w) * fade * 0.7) for w, a in zip(WALL, ACCENT))
                pygame.draw.aaline(self.screen, color, points[k - 1], points[k])

        sim, slug = self.sim, self.config.slug
        joints = to_px(sim.joints())
        for i, (link, th, pin) in enumerate(zip(self.config.links, sim.theta, joints)):
            along = np.array([-np.sin(th), -np.cos(th)])
            across = np.array([-along[1], along[0]])  # the link's left on screen
            along, across = along * (1, self.squash), across * (1, self.squash)
            tail = pin - along * link.parent_pin * link.length * scale
            head = tail + along * link.length * scale
            color = WOODS[i]
            dark = tuple(int(c * 0.88) for c in color)
            self.polygon([tail + across * half, head + across * half,
                          head - across * half, tail - across * half], color)
            for k in (-0.5, 0.05, 0.55):
                inset = along * half * (0.5 + abs(k))
                pygame.draw.aaline(self.screen, dark, tail + inset + across * half * k,
                                   head - inset + across * half * k)
            for start, end in link.weight_spans():
                if end - start > 1e-6:
                    a, b = tail + along * start * scale, tail + along * end * scale
                    side = across * half * 0.8
                    self.polygon([a + side, b + side, b - side, a - side], BRASS)
            if i == sim.host:
                self.draw_track_and_slug(link, tail, along, across, scale)
        for pin in joints:
            self.disc(pin, half * 0.45, (70, 46, 30))
            self.disc(pin, half * 0.28, (226, 196, 150))
        self.draw_fader()

    def draw_track_and_slug(self, link, tail, along, across, scale):
        slug, sim = self.config.slug, self.sim
        side = across * slug.offset * scale
        a = tail + along * slug.track_start * link.length * scale + side
        b = tail + along * slug.track_end * link.length * scale + side
        if slug.hidden:
            groove = across * SLUG_WIDTH / 2 * scale * 1.05
            self.polygon([a + groove, b + groove, b - groove, a - groove], GROOVE)
        else:  # an outside rail on standoffs
            pygame.draw.line(self.screen, (120, 120, 126), a, b, 3)
            for end in (a, b):
                pygame.draw.line(self.screen, (120, 120, 126), end, end - side, 2)
        centre = tail + along * (link.parent_pin * link.length + sim.s) * scale + side
        length, width = along * slug.length / 2 * scale, across * SLUG_WIDTH / 2 * scale
        self.polygon([centre + length + width, centre - length + width,
                      centre - length - width, centre + length - width], BRASS)
        pygame.draw.aalines(self.screen, (150, 120, 50), True,
                            [centre + length + width, centre - length + width,
                             centre - length - width, centre + length - width])

    def draw_fader(self):
        """Track position strip: where the slug is, and where it is being sent."""
        f, sim = self.fader_rect(), self.sim
        to_x = lambda s: f.x + (s - sim.lo) / (sim.hi - sim.lo) * f.w
        active = self.mouse_down and not self.grab_mode
        label = ("Mouse: hold left click and move left / right" if not self.grab_mode
                 else "Mouse: hold left click on the link to drag the slug")
        self.screen.blit(self.font.render(label, True, ACCENT if active else MUTED), (f.x, f.y - 18))
        for text, right in (("tail end", False), ("head end", True)):
            ends = self.font.render(text, True, MUTED)
            self.screen.blit(ends, (f.right - ends.get_width() if right else f.x, f.bottom + 3))
        pygame.draw.rect(self.screen, TRACK, f, border_radius=8)
        if self.target is not None:
            pygame.draw.line(self.screen, ACCENT, (to_x(self.target), f.y - 3), (to_x(self.target), f.bottom + 3), 2)
        x = to_x(sim.s)
        pygame.draw.rect(self.screen, BRASS, (x - 9, f.y + 1, 18, f.h - 2), border_radius=6)

    def draw_panel(self):
        h = self.screen.get_height()
        pygame.draw.rect(self.screen, PANEL_BG, (0, 0, PANEL, h))
        self.scroll = int(np.clip(self.scroll, 0, max(0, self.panel_height - h)))
        x, y, w = 16, 12 - self.scroll, PANEL - 32
        sim = self.sim
        periods, inner, outer = sim.periods(), sim.periods(sim.lo), sim.periods(sim.hi)
        for title, sliders in self.groups:
            self.screen.blit(self.bold.render(title, True, INK), (x, y))
            if title.startswith("Link "):
                i = int(title[5:]) - self.first_link
                mass = sim.link_mass[i] + (self.config.slug.mass if i == sim.host else 0)
                side = self.font.render(f"{mass * 1000:.0f} g" + (" with slug" if i == sim.host else ""),
                                        True, MUTED)
                self.screen.blit(side, (x + w - side.get_width(), y))
            y += 21
            for s in sliders:
                s.draw(self.screen, self.font, x, y, w)
                y += 21
            if title.startswith("Link "):
                fmt = lambda t: f"{t:.2f} s" if t < 60 else "balanced"
                text = f"Period now {fmt(periods[i])}"
                self.screen.blit(self.font.render(text, True, INK), (x, y))
                y += 19
                spread = self.font.render(f"slug at tail end {fmt(inner[i])}, head end {fmt(outer[i])}",
                                          True, MUTED)
                self.screen.blit(spread, (x, y))
                y += 21
            y += 7
        status = self.message if self.message_time > 0 else "Paused" if self.paused else ""
        lines = [(status, ACCENT)] + [(text, MUTED) for text in self.help_lines]
        footer = 22 * len(lines) + 8
        self.panel_height = y + self.scroll + footer
        y = max(y, h - footer)
        for text, color in lines:
            self.screen.blit(self.font.render(text, True, color), (x, y))
            y += 22

    def draw_readout(self):
        left = self.screen.get_width() - RIGHT_PANEL
        h = self.screen.get_height()
        pygame.draw.rect(self.screen, PANEL_BG, (left, 0, RIGHT_PANEL, h))
        self.right_scroll = int(np.clip(self.right_scroll, 0, max(0, self.right_height - h)))
        x, y, w = left + 16, 12 - self.right_scroll, RIGHT_PANEL - 32
        for title, sliders in self.right_groups:
            self.screen.blit(self.bold.render(title, True, INK), (x, y))
            y += 21
            for s in sliders:
                s.draw(self.screen, self.font, x, y, w)
                y += 21
            y += 7

        self.screen.blit(self.bold.render("As built", True, INK), (x, y))
        y = self.draw_rows(self.built_rows(), x, y + 21, w) + 7
        self.screen.blit(self.bold.render("Live", True, INK), (x, y))
        y = self.draw_rows(self.live_rows(), x, y + 21, w)
        self.right_height = y + self.right_scroll + 12

    def built_rows(self):
        sim, slug, act = self.sim, self.config.slug, self.config.actuator
        return [
            ("Slug length", f"{slug.length * 1e3:.0f} mm, travel {(sim.hi - sim.lo) * 1e3:.0f} mm"),
            ("Track", "hidden channel" if slug.hidden else "outside rail"),
            ("Top speed, push", f"{act.max_speed * 1e3:.0f} mm/s, {act.stall_force * act.efficiency:.1f} N"),
            ("Rotor feels like", f"{act.reflected_mass:.2f} kg at the slug"),
            ("Swing can push slug", "no (self-locking)" if act.self_locking else "yes"),
            ("Winding", f"{act.resistance:.1f} Ω, stall {act.rated_voltage / act.resistance:.2f} A"),
        ]

    def live_rows(self):
        sim = self.sim
        rows = [
            ("Slug driven by", self.source),
            ("Slug position", f"{(sim.s - sim.lo) * 1e3:.0f} of {(sim.hi - sim.lo) * 1e3:.0f} mm"),
            ("Slug speed", f"{sim.sdot * 1e3:+.0f} mm/s"),
            ("Motor force", "off" if self.voltage is None else f"{sim.actuator_force(self.voltage):+.2f} N"),
            ("Transmission", "stuck" if sim.stuck else "moving"),
            ("Average power (10 s)", f"{self.power * 1e3:.0f} mW"),
            ("Energy above rest", f"{sim.energy_above_rest() * 1e3:.0f} mJ"),
            ("End-stop knocks", f"{sim.knocks}"),
            ("Link 1 above hanging", f"{abs((sim.theta[0] % (2 * np.pi)) - np.pi) / np.pi * 180:.0f}\u00b0 of 180\u00b0"),
        ]
        return rows + [(f"Link {i + self.first_link} speed", f"{w * 60 / (2 * np.pi):+.0f} rpm")
                       for i, w in enumerate(sim.omega)]

    def draw(self):
        self.draw_scene()
        self.draw_panel()
        self.draw_readout()
        pygame.display.flip()


if __name__ == "__main__":
    args = sys.argv[1:]
    if args[:1] == ["--built"] and len(args) <= 2:
        from built import built
        config = built(pin=float(args[1]) / 1e3 if len(args) == 2 else 0.03)
    elif len(args) <= 1:
        config = SlidingConfig.load(args[0]) if args else SlidingConfig()
    else:
        sys.exit("usage: python slider_app.py [design.json | --built [pin mm]]")
    SliderApp(config).run()
