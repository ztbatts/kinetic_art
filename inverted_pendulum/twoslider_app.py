"""Interactive two-slider pendulum. Run `python twoslider_app.py [my_design.json]`.

Link 2's pin rides a block that slides along link 1, and a slug slides along link 2
(twoslider.py). Both links are balanced when the block and slug are centred.

* Left / right arrows move the slug; up / down arrows move the block.
* Hold the left mouse button: left-right moves the slug, up-down moves the block.
* 1 and 2 switch on auto spin for link 1 and link 2. Z sends both sliders back to
  their balance points.
"""

from pathlib import Path
import sys

import numpy as np
import pygame

from app import ACCENT, BRASS, INK, MUTED, TRACK, Slider, attr_slider
from physics import LINK_WIDTH
from slider import END_MARGIN, servo_voltage
from slider_app import DT, FADER_HEIGHT, SliderApp
from twoslider import BLOCK_LENGTH, Spin, TwoSliderConfig, TwoSliderPendulum

BLOCK = (96, 100, 108)


class TwoSliderApp(SliderApp):
    title = "Two-slider pendulum"
    save_path = Path(__file__).with_name("twoslider_config.json")
    help_lines = [
        "← / →: slug along link 2",
        "↑ / ↓: link 2's pin along link 1",
        "Hold left click: mouse moves both",
        "M: mouse drags the sliders themselves",
        "1 / 2: auto spin link 1 / link 2   Z: centre both",
        "P: auto pump   F: free slug   T: trail",
        "Space: pause   R: reset   H: hang   S: save",
    ]

    def __init__(self, config, size=(1360, 760)):
        self.rail_hold = 0.0
        self.rail_target = None
        self.rail_voltage = None
        self.rail_source = "holding"
        self.rail_direction = 0
        self.rail_mouse = None
        self.rail_power = 0.0
        self.spin1 = None
        self.spin_rate = [2.0, 2.0]  # rad/s, links 1 and 2
        self.spin_reach = [0.02, 0.02]  # m
        super().__init__(config, size)

    # --- setup ----------------------------------------------------------------

    def make_sim(self):
        return TwoSliderPendulum(self.config)

    def reset(self):
        """Both sliders centred, the links at rest where they would stay."""
        self.sim = self.make_sim()
        self.sim.theta = np.array([0.4, 1.3])
        self.after_jump()

    def after_jump(self):
        super().after_jump()
        self.rail_hold = self.sim.s1
        self.rail_power = 0.0

    def make_swing(self):
        self.message, self.message_time = "Swing-up is for the one-slider machine: try 1 and 2", 3.0

    def build_sliders(self):
        super().build_sliders()
        cfg = self.config
        pct = lambda v: f"{v * 100:.1f}%"
        drop = ("Links", "Slug on link", "Child pin")
        self.groups = [(title, [s for s in sliders if s.label not in drop])
                       for title, sliders in self.groups]
        self.right_groups.insert(0, ("Rail (link 2's pin on link 1)", [
            Slider("Block mass", 0, 200, lambda: cfg.block_mass * 1e3,
                   lambda v: setattr(cfg, "block_mass", v / 1e3), lambda v: f"{v:.0f} g", 1),
            attr_slider("Rail start", 0, 1, cfg, "rail_start", pct, 0.005),
            attr_slider("Rail end", 0, 1, cfg, "rail_end", pct, 0.005),
            attr_slider("Rail friction", 0, 2, cfg, "rail_friction", lambda v: f"{v:.2f} N·s/m", 0.01),
        ]))
        spin = []
        for i in (0, 1):
            spin.append(Slider(f"Link {i + 1} speed", 2, 60, lambda i=i: self.spin_rate[i] * 30 / np.pi,
                               lambda v, i=i: self.spin_rate.__setitem__(i, v * np.pi / 30),
                               lambda v: f"{v:.0f} rpm", 1))
            spin.append(Slider(f"Link {i + 1} reach", 1, 100, lambda i=i: self.spin_reach[i] * 1e3,
                               lambda v, i=i: self.spin_reach.__setitem__(i, v / 1e3),
                               lambda v: f"{v:.0f} mm", 1))
        self.right_groups.insert(1, ("Auto spin (1, 2)", spin))

    # --- geometry -------------------------------------------------------------

    def view(self):
        scene = self.scene_rect()
        link1, link2 = self.config.links
        lo, hi = self.config.rail_limits()
        far = lambda link: link.length * max(link.parent_pin, 1 - link.parent_pin)
        reach = max(far(link1), max(abs(lo), abs(hi)) + far(link2)) + abs(self.config.slug.offset)
        usable = min(scene.w, scene.h - 2 * FADER_HEIGHT)
        scale = 0.46 * usable / (reach + LINK_WIDTH)
        return np.array([scene.centerx, (scene.h - FADER_HEIGHT) / 2]), scale

    def rail_fader_rect(self):
        scene = self.scene_rect()
        return pygame.Rect(scene.x + 22, scene.y + 60, 16, scene.h - FADER_HEIGHT - 120)

    def rail_mouse_target(self):
        """Where the mouse asks link 2's pin to go."""
        sim, (mx, my) = self.sim, pygame.mouse.get_pos()
        margin = min(END_MARGIN, (sim.rail_hi - sim.rail_lo) / 4)
        lo, hi = sim.rail_lo + margin, sim.rail_hi - margin
        if self.grab_mode:
            base, scale = self.view()
            cursor = np.array([mx - base[0], (base[1] - my) / self.squash]) / scale
            th = sim.theta[0]
            return float(np.clip(cursor @ (-np.sin(th), np.cos(th)), lo, hi))
        f = self.rail_fader_rect()
        return float(lo + np.clip((f.bottom - my) / f.h, 0, 1) * (hi - lo))

    # --- input and simulation -------------------------------------------------

    def handle(self, event):
        if event.type == pygame.KEYDOWN:
            if event.key == pygame.K_1:
                self.spin1 = None if self.spin1 else Spin(0)
            elif event.key == pygame.K_2:
                self.swing = None if self.swing else Spin(1)
                self.pumping = False
            elif event.key == pygame.K_z:
                self.spin1 = self.swing = None
                self.pumping = False
                self.rail_hold, self.hold = self.sim.balance_points()
        elif event.type == pygame.MOUSEBUTTONUP and event.button == 1 and self.mouse_down:
            self.rail_hold = self.sim.s1
        return super().handle(event)

    def update(self, elapsed):
        pressed = pygame.key.get_pressed()
        self.rail_direction = int(pressed[pygame.K_UP]) - int(pressed[pygame.K_DOWN])
        self.rail_mouse = self.rail_mouse_target() if self.mouse_down else None
        super().update(elapsed)

    def step_sim(self):
        sim = self.sim
        rated = self.config.rail_actuator.rated_voltage
        for spin in (self.spin1, self.swing):
            if isinstance(spin, Spin):
                spin.rate, spin.reach = self.spin_rate[spin.link], self.spin_reach[spin.link]
        if self.rail_direction:
            self.rail_source, self.rail_target = "arrow keys", None
            self.rail_voltage = rated * self.rail_direction
            self.rail_hold = sim.s1
        else:
            if self.rail_mouse is not None:
                self.rail_source, self.rail_target = "mouse", self.rail_mouse
                self.rail_hold = self.rail_target
            elif self.spin1:
                self.rail_source, self.rail_target = self.spin1.label, self.spin1.target(sim)
                self.rail_hold = self.rail_target
            else:
                self.rail_source, self.rail_target = "holding", self.rail_hold
            self.rail_voltage = servo_voltage(self.rail_target, sim.s1, rated)
        used = sim.rail_energy
        sim.step(self.voltage, self.rail_voltage, DT)
        self.rail_power += ((sim.rail_energy - used) / DT - self.rail_power) * DT / 10

    # --- drawing --------------------------------------------------------------

    def draw_scene(self):
        super().draw_scene()
        base, scale = self.view()
        sim, link = self.sim, self.config.links[0]
        th = sim.theta[0]
        along = np.array([-np.sin(th), -np.cos(th) * self.squash])
        across = np.array([np.cos(th) * self.squash, -np.sin(th)])
        lo, hi = self.config.rail_limits()
        half = BLOCK_LENGTH / 2
        for end in (lo - half, hi + half):  # the rail's end stops
            at = base + along * end * scale
            side = across * LINK_WIDTH * 0.75 * scale
            pygame.draw.line(self.screen, BLOCK, at - side, at + side, 2)
        centre = base + along * sim.s1 * scale
        a, b = along * half * scale, across * LINK_WIDTH * 0.7 * scale
        pygame.draw.lines(self.screen, BLOCK, True, [centre + a + b, centre - a + b,
                                                    centre - a - b, centre + a - b], 2)
        self.draw_rail_fader()

    def draw_rail_fader(self):
        f, sim = self.rail_fader_rect(), self.sim
        to_y = lambda s: f.bottom - (s - sim.rail_lo) / (sim.rail_hi - sim.rail_lo) * f.h
        self.screen.blit(self.font.render("Link 2's pin on link 1", True,
                                          ACCENT if self.mouse_down and not self.grab_mode else MUTED),
                         (f.x - 6, f.y - 22))
        pygame.draw.rect(self.screen, TRACK, f, border_radius=8)
        if self.rail_target is not None:
            y = to_y(self.rail_target)
            pygame.draw.line(self.screen, ACCENT, (f.x - 3, y), (f.right + 3, y), 2)
        pygame.draw.rect(self.screen, BLOCK, (f.x + 1, to_y(sim.s1) - 9, f.w - 2, 18), border_radius=6)

    def built_rows(self):
        sim, act = self.sim, self.config.rail_actuator
        return super().built_rows() + [
            ("Rail travel", f"{(sim.rail_hi - sim.rail_lo) * 1e3:.0f} mm"),
            ("Block carries", f"{sim.carried * 1e3:.0f} g"),
            ("Rail top speed, push", f"{act.max_speed * 1e3:.0f} mm/s, {act.stall_force * act.efficiency:.1f} N"),
        ]

    def live_rows(self):
        sim = self.sim
        rows = [row for row in super().live_rows() if row[0] != "Link 1 above hanging"]
        return [
            ("Block driven by", self.rail_source),
            ("Block position", f"{sim.s1 * 1e3:+.0f} mm from joint 1"),
            ("Block speed", f"{sim.s1dot * 1e3:+.0f} mm/s"),
            ("Rail power (10 s)", f"{self.rail_power * 1e3:.0f} mW"),
            ("Rail end-stop knocks", f"{sim.rail_knocks}"),
        ] + rows


if __name__ == "__main__":
    if len(sys.argv) > 2:
        sys.exit("usage: python twoslider_app.py [design.json]")
    TwoSliderApp(TwoSliderConfig.load(sys.argv[1]) if len(sys.argv) == 2 else TwoSliderConfig()).run()
