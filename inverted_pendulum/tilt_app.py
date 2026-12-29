"""Sliding-mass pendulum on a tilting frame. Run `python tilt_app.py [my_design.json]`.

Everything from slider_app.py, plus a slow motor that leans the whole mechanism back
to weaken the gravity it swings in. The up and down arrows (or the slider) tilt it.
"""

from pathlib import Path
import sys

import numpy as np
import pygame

from app import ACCENT, INK, MUTED, POST, WALL, WOODS, Slider, attr_slider
from physics import GRAVITY, LINK_WIDTH
from slider_app import DT, FADER_HEIGHT, SliderApp
from tilt import TILT_LIMIT, TiltConfig, TiltingPendulum, TiltServo

BOARD, ROD = (222, 206, 182), (150, 154, 160)
INSET = 190  # px, side view


class TiltApp(SliderApp):
    title = "Tilting sliding-mass pendulum"
    save_path = Path(__file__).with_name("tilt_config.json")
    first_link = 2  # link 1 is the frame
    help_lines = [
        "↑ / ↓: tilt back / forward   0: upright",
        "V: view square-on or from the front",
    ] + SliderApp.help_lines

    def __init__(self, config, size=(1360, 760)):
        self.tilt_target = 0.0  # rad
        self.from_front = False
        self.tilt_power = 0.0
        self.tilt_voltage = None
        super().__init__(config, size)

    def make_sim(self):
        """A reset keeps the present tilt."""
        sim = TiltingPendulum(self.config, tilt=self.sim.tilt if self.sim else self.tilt_target)
        self.servo = TiltServo(sim)
        self.tilt_power = 0.0
        return sim

    @property
    def squash(self):
        """Seen from the front, a tilted mechanism looks shorter."""
        return max(np.cos(self.sim.tilt), 0.01) if self.from_front else 1.0

    def set_tilt_target(self, degrees):
        self.tilt_target = float(np.clip(np.radians(degrees), -TILT_LIMIT, TILT_LIMIT))

    def build_sliders(self):
        super().build_sliders()
        cfg, frame, drive = self.config, self.config.frame, self.config.tilt_drive
        pct = lambda v: f"{v * 100:.1f}%"
        cm = lambda v: f"{v * 100:.1f} cm"
        self.groups[0][1][2].label = "Swing links"
        self.groups.insert(1, ("Frame (link 1)", [
            attr_slider("Length", 0.05, 0.80, frame, "length", cm, 0.01),
            attr_slider("Width", 0.02, 0.60, frame, "width", cm, 0.01),
            attr_slider("Thickness", 0.004, 0.030, frame, "thickness", cm, 0.001),
            attr_slider("Axis pin", 0, 1, frame, "axis_pin", pct, 0.005),
            attr_slider("Link 2 pin", 0, 1, frame, "pendulum_pin", pct, 0.005),
        ]))
        self.right_groups.insert(0, ("Tilt (joint 1)", [
            Slider("Target", -90, 90, lambda: np.degrees(self.tilt_target), self.set_tilt_target,
                   lambda v: f"{v:+.0f}°", 1),
            Slider("Tilt speed", 0.5, 30, lambda: np.degrees(cfg.tilt_speed),
                   lambda v: setattr(cfg, "tilt_speed", np.radians(v)), lambda v: f"{v:.1f} °/s", 0.5),
        ]))
        self.right_groups.append(("Tilt drive", [
            attr_slider("Voltage", 1, 24, drive, "rated_voltage", lambda v: f"{v:.1f} V", 0.1),
            attr_slider("Stall torque", 0.1, 10, drive, "stall_torque", lambda v: f"{v:.1f} N·m", 0.1),
            attr_slider("No-load speed", 0.5, 20, drive, "max_rpm", lambda v: f"{v:.1f} rpm", 0.5),
            attr_slider("Gear ratio", 1, 3000, drive, "gear_ratio", lambda v: f"{v:.0f}:1", 1),
            Slider("Rotor inertia", 0, 20, lambda: drive.rotor_inertia * 1e7,
                   lambda v: setattr(drive, "rotor_inertia", v / 1e7), lambda v: f"{v:.1f} g·cm²", 0.1),
            attr_slider("Efficiency", 0.05, 1, drive, "efficiency", lambda v: f"{v:.2f}", 0.01),
            attr_slider("Backdrive eff.", -2, 1, drive, "backdrive_efficiency",
                        lambda v: f"{v:.2f}" + (" (locks)" if v <= 0 else ""), 0.01),
            attr_slider("Preload drag", 0, 1, drive, "preload_friction", lambda v: f"{v:.2f} N·m", 0.01),
        ]))

    # --- input and simulation -------------------------------------------------

    def handle(self, event):
        if event.type == pygame.KEYDOWN:
            if event.key == pygame.K_0:
                self.tilt_target = 0.0
            elif event.key == pygame.K_v:
                self.from_front = not self.from_front
        return super().handle(event)

    def update(self, elapsed):
        pressed = pygame.key.get_pressed()
        direction = int(pressed[pygame.K_UP]) - int(pressed[pygame.K_DOWN])
        if direction and not self.paused:
            # Lead the board by a couple of degrees, so letting go stops it soon.
            lead = self.sim.tilt + direction * max(np.radians(2), self.config.tilt_speed * 0.2)
            self.tilt_target = float(np.clip(lead, -TILT_LIMIT, TILT_LIMIT))
        super().update(elapsed)

    def step_sim(self):
        sim = self.sim
        self.tilt_voltage = self.servo.voltage(sim, self.tilt_target, DT)
        used = sim.tilt_energy
        sim.step(self.voltage, self.tilt_voltage, DT)
        self.tilt_power += ((sim.tilt_energy - used) / DT - self.tilt_power) * DT / 10

    def built_rows(self):
        frame, drive = self.config.frame, self.config.tilt_drive
        return super().built_rows() + [
            ("Frame", f"{frame.mass * 1e3:.0f} g, {frame.inertia * 1e4:.0f} kg·cm²"),
            ("Tilt motor can lift", f"{drive.stall_torque * drive.efficiency:.2f} N·m"),
            ("Tilt holds unpowered", "yes (self-locking)" if drive.self_locking else "no"),
        ]

    def live_rows(self):
        sim = self.sim
        state = ("turning" if not sim.tilt_held else
                 "holding, power off" if self.tilt_voltage is None else "holding, powered")
        return [
            ("Tilt", f"{np.degrees(sim.tilt):+.1f}°, {np.degrees(sim.tilt_rate):+.1f} °/s"),
            ("Gravity in plane", f"{sim.gravity / GRAVITY:.2f} g"),
            ("Load on joint 1", f"{sim.tilt_load():+.2f} N·m"),
            ("Tilt motor", state),
            ("Tilt power (10 s)", f"{self.tilt_power * 1e3:.0f} mW"),
        ] + super().live_rows()

    # --- drawing --------------------------------------------------------------

    def draw_base(self, scene, base, scale):
        """Joint 1's rod between two posts, and the frame it carries."""
        frame = self.config.frame
        up = scale * self.squash
        axis_y = base[1] + frame.pin_height * up
        half_w = frame.width / 2 * scale
        floor = scene.bottom - FADER_HEIGHT
        for side in (-1, 1):
            x = base[0] + side * (half_w + 34)
            pygame.draw.rect(self.screen, POST, (x - 7, axis_y - 10, 14, floor - axis_y + 10))
        top = axis_y - (1 - frame.axis_pin) * frame.length * up
        height = max(frame.length * up, 3)
        pygame.draw.rect(self.screen, BOARD, (base[0] - half_w, top, 2 * half_w, height))
        pygame.draw.rect(self.screen, WOODS[1], (base[0] - half_w, top, 2 * half_w, height), 1)
        pygame.draw.line(self.screen, ROD, (base[0] - half_w - 44, axis_y),
                         (base[0] + half_w + 44, axis_y), 5)

    def draw_scene(self):
        super().draw_scene()
        self.draw_side_view()
        view = "from the front" if self.from_front else "square-on to the frame"
        scene = self.scene_rect()
        self.screen.blit(self.font.render(f"View: {view} (V)", True, MUTED), (scene.x + 14, 10))

    def draw_side_view(self):
        """Looking along the tilt axis: the viewer is on the left, +X to the right."""
        scene, sim, cfg = self.scene_rect(), self.sim, self.config
        box = pygame.Rect(scene.right - INSET - 12, 12, INSET, INSET)
        pygame.draw.rect(self.screen, WALL, box)
        pygame.draw.rect(self.screen, MUTED, box, 1)
        centre = np.array([box.centerx, box.centery])
        frame = cfg.frame
        reach = max(frame.axis_pin, 1 - frame.axis_pin) * frame.length
        swing = abs(frame.pin_height) + 0.02
        for link in cfg.links:
            reach = max(reach, swing + link.length * max(link.parent_pin, 1 - link.parent_pin))
            swing += abs(link.child_pin - link.parent_pin) * link.length
        scale = (INSET / 2 - 22) / reach
        sin, cos = np.sin(sim.tilt), np.cos(sim.tilt)

        def to_px(y, d):  # height up the board and depth behind it
            return centre + scale * np.array([y * sin + d * cos, -(y * cos - d * sin)])

        ground = box.bottom - 12
        pygame.draw.line(self.screen, POST, centre, (centre[0], ground), 5)
        pygame.draw.line(self.screen, POST, (box.x + 8, ground), (box.right - 8, ground), 2)
        pygame.draw.line(self.screen, WOODS[1], to_px(-frame.axis_pin * frame.length, 0),
                         to_px((1 - frame.axis_pin) * frame.length, 0),
                         max(int(frame.thickness * scale), 4))
        for i, (link, th, pin) in enumerate(zip(cfg.links, sim.theta, sim.joints())):
            y, d = pin[1] + frame.pin_height, frame.layer_depth(i)
            tail = y - link.parent_pin * link.length * np.cos(th)
            pygame.draw.line(self.screen, WOODS[i if i != 1 else 3], to_px(tail, d),
                             to_px(tail + link.length * np.cos(th), d), 3)
        self.disc(centre, 4, INK)
        text = self.font.render(f"{np.degrees(sim.tilt):+.0f}°  {sim.gravity / GRAVITY:.2f} g", True, ACCENT)
        self.screen.blit(text, (box.right - text.get_width() - 8, box.y + 4))
        self.screen.blit(self.font.render("Side", True, MUTED), (box.x + 8, box.y + 4))
        self.screen.blit(self.font.render("viewer", True, MUTED), (box.x + 6, box.centery - 10))


if __name__ == "__main__":
    if len(sys.argv) > 2:
        sys.exit("usage: python tilt_app.py [design.json]")
    TiltApp(TiltConfig.load(sys.argv[1]) if len(sys.argv) == 2 else TiltConfig()).run()
