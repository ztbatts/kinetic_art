# Inverted pendulum

A 2D simulator for a chain of 1-5 wooden links, kept moving by a hidden magnet
and coil.

```
pip install -r requirements.txt
python app.py
```

On Windows you can instead double-click `run.bat`, which also installs the
requirements the first time.

A magnet sits in one end of link 1. Each time it swings past the coil, a short
pulse of current repels it. Hold the **left mouse button** to move link 1 by hand:
it turns toward the cursor, with torque limits set by the "Hand / motor" sliders.

| Key | Action |
| --- | --- |
| Space | Pause |
| R | Reset to the starting pose |
| H | Hang at rest, to watch it start itself |
| C | Coil supply on or off |
| S | Save the current design to `config.json` |

Reopen a saved design with `python app.py config.json`, or one of the designs in
`designs/`, such as `python app.py designs/matched_periods.json`. Designs saved before the
coil was added still load, with no coil installed. They now feel air drag.

## Designing a structure

Pins are placed along each link from its tail (0%) to its head (100%):

- **Parent pin**: where the link attaches to the one before it (or to the base).
- **Child pin**: where the next link attaches to it.

The **gravity** figure beside each link is the peak torque that gravity exerts
about its parent pin, counting everything it carries. Positive means the head
falls, negative means the tail falls, near zero means balanced like a mobile.

- Keep link 1 close to balanced, but with the **magnet end heavier**. Otherwise
  it settles with the magnet at the top and never passes the coil.
- Keep the outer links unbalanced. Links pinned at their balance point cannot
  push on each other, so the motion is not chaotic.
- The magnet's own mass counts, so recheck the balance after resizing it.

**Hidden weights.** Each link can carry a brass slug in each end, let into a
pocket that leaves 2 mm of wood at the sides, 1 mm on each face and 5 mm at the
end (inboard of the magnet in link 1). The app draws them in brass so you can see
them. Weights trade wood for brass, so they change balance and inertia without
changing the look. If a slider would make the slugs longer than the link, they
shrink to fit.

**Periods and coupling.** Under each link the app shows:

- **Period**: how long one small swing takes for that link alone, with the other
  links held still. For a plain bar pinned a distance `e` from its centre,
  `T = 2π √((L²/12 + e²) / (g e))`. Pinning nearer the centre slows it.
- **Coupling to next**: 0 to 1, how strongly this link and the next push on each
  other. With equal periods, small swings hand their energy across in about
  `T / (2 × coupling)`.

For gentle swings, matched periods and strong coupling give a slow back-and-forth
exchange. Once the coil keeps it tumbling, that rule no longer holds; see
"What the simulations found" below.

The starting design (`designs/default.json`) came out of the study described in
"What the simulations found". Link 1 is 43 cm with 24 g of brass behind the
magnet, and link 2 is 39 cm with 20 g in each end. In the full simulator it trades
energy between the links 15-25 times a minute from every start tried, including
from rest, on 23-31 mW from a 5 V supply.

`designs/matched_periods.json` has both periods matched near 1.9 s, for
comparison. It exchanges only 2-5 times a minute and needs about 60-75 mW.

At rest the magnet sits over the coil, which is an unstable balance once the coil
is energised. With the coil 1° off centre, the start pulse tips it off. Press H to
watch.

## Designing the coil

The sliders are physical dimensions, and "Coil as built" shows what to expect on
a multimeter. The gap runs from the magnet's face to the nearest *winding*, so it
includes the bobbin's flange and any wood in between. For a bought coil, set its
datasheet values in the saved JSON, which override the computed ones:

```json
"turns": 1500, "resistance": 16.0, "inductance": 0.03
```

Keep the winding dimensions realistic too, since they shape the field. Magnet
grade is `remanence` in the JSON: about 1.30 T for N42, 1.45 T for N52.

"Full current" is supply voltage over resistance. The switch, diode and supply
must handle it, and the coil must not overheat if the switch ever sticks on.

## Model

**Links**
- Rigid hardwood bars (700 kg/m³), 2 cm wide and 1 cm deep. Pins have no mass.
  Pin and magnet holes are ignored.
- Brass weights (8,500 kg/m³) replace the wood they sit in.
- Links pass in front of each other and the coil, with no collisions.
- Viscous friction at each joint. The default is a guess: measure yours. Dry
  (static) friction is not modelled.
- Quasi-steady air drag on the links' 1 cm edges, with a drag coefficient of 1.5.

**Magnet and coil** (`coil.py`)
- The magnet is a uniformly magnetised cylinder lying along link 1, flush with its
  end. The coil is a round, air-cored winding aimed at the base pin.
- Torque and back-EMF both come from the same flux curve, computed from the exact
  field of current loops, so energy is conserved between circuit and mechanism.
- Turns assume neat square packing with 10% enamel. Hand winding usually fits
  fewer. Resistance is for copper at 20 °C.
- Coil inductance and a flyback diode are included. With the supply off, the diode
  conducts if the magnet induces more than its 0.7 V drop, which brakes slightly.
- A start pulse fires after 3 s with no pass. The magnet's rest position over an
  energised coil is unstable, so a small coil offset (1° by default) lets the
  pulse tip it off. "Resume below" makes the drive push until link 1 passes
  faster than "Push below", then coast until it passes slower than this.
- The switch is assumed to know exactly when the magnet is centred and how fast it
  is going. A real build needs a Hall sensor or the coil's own induced voltage.
- Not modelled: iron or steel near the magnet (which would attract it), eddy
  currents in nearby metal, supply sag and switch losses.

**Motor** (optional, and what the left mouse button uses)
- Ideal: `torque = k * current`, `current = (V - k * speed) / R`, and open circuit
  when released. No inductance, rotor inertia or gear friction.

**Integration**: 1 ms steps, RK4 for gravity and inertia, with motor, friction and
coil current integrated exactly within each step.

`physics.py` and `coil.py` have no graphics dependency, and the flux calculation
already accepts any 3D magnet pose. Run the checks with `python test_physics.py`.

## Sliding-mass pendulum (separate simulator)

```
python slider_app.py
```

or double-click `run_slider.bat`. No pin is driven. A brass slug slides along a
track on one link (link 2 by default), pushed by an idealized linear actuator, and
the links swing in response, the way a swing responds to a child standing up and
squatting. Choose 1-3 links and which one carries the slug.

| Input | Action |
| --- | --- |
| ← / → (or A / D) | Push the slug toward the host link's tail / head at full voltage |
| Hold left click, move left / right | The slug follows the mouse along the bar at the bottom |
| M | Mouse mode: drag the slug on the link itself instead of the bar |
| P | Auto pump on or off |
| F | When nothing is driving it, let the slug slide freely instead of holding still |
| T | Trail of the last link's tip |
| Space, R, H, S | Pause, reset (hang and nudge), hang at rest, save to `slider_config.json` |

Open a saved design with `python slider_app.py slider_config.json`.

**How the slug adds energy.** Sliding along its track, the slug pushes no pin
directly. It changes the link's balance and inertia. The swing tugs on the slug
along the track (centrifugal force plus gravity). Pulling the slug in against a
strong tug, and letting it out when the tug is weak, does net work on the swing:
the work per cycle is minus the loop integral of the tug over the slug's position.
The auto pump does exactly that: it sends the slug to the tail end while the tug is
above its running average and to the head end while it is below. It holds still
once the energy above rest passes "Stop above". This pumps at the swing's own
frequency (gravity along the track) and at twice it (centrifugal force), like a
child on a swing.

**Period readouts.** Under each link: its period now, and with the slug at either
end. A host pinned at its middle, with the track centred on the pin, gives the same
period at both ends. There the slug acts by tipping the link's balance, not by
changing its period.

**Model.**
- **Equations:** absolute link angles plus the slug position, from Kane's method.
  They are checked against an independent Euler-Lagrange calculation in
  `test_slider.py`.
- **Slug:** a brass block in the same 16 × 8 mm pocket as the hidden weights, so its
  length follows from its mass. A track inside the wood (offset under 1 cm) is cut
  as a channel, and the wood removed is subtracted from the link. A larger offset
  means an outside rail and no channel.
- **End stops:** the slug stops dead at each end, an inelastic knock that the
  readout counts. Controllers aim 4 mm short of the ends.
- **Drive:** a DC gearmotor (stall torque and no-load speed at its output shaft,
  back-EMF, no inductance) turning a lead screw or a pinion on a rack. "Travel per
  rev" is the screw's lead or the pinion's circumference. The transmission adds two
  things an ideal actuator lacks:
  - **Rotor inertia.** The motor's rotor is felt at the slug as a mass
    J·N²/r², where r is the travel per radian. A geared N20 on a rack feels like
    0.85 kg at the slug, 14 times the slug itself, so reversing it takes real force.
  - **Friction with sticking.** There is a fixed preload drag. The motor loses
    (1 − efficiency) of its force, and the transmission resists
    (1 − backdrive efficiency) of any load that pushes the slug along.
    With a backdrive efficiency of zero or less the drive is self-locking: the swing
    cannot move the slug, so it holds without power, as a fine-lead screw or a worm
    gear does. For a screw, backdrive efficiency ≈ 2 − 1/efficiency.

  The "Drive" presets are typical catalogue figures, all using an N20 micro gearmotor
  at 6 V. Check them against the parts you buy. The rotor inertia is an estimate.

  | Preset | Motor | Transmission |
  | --- | --- | --- |
  | Ideal | no friction, no rotor | the original idealized actuator |
  | Rack 30:1 | 1000 rpm | pinion of 16 teeth, module 0.5 |
  | Screw 8 mm | 3200 rpm (10:1) | T8 four-start screw, brass nut |
  | Screw 0.5 mm | 1000 rpm | M3 threaded rod, self-locking |

  A 500 Hz position servo drives the motor toward its target. The power readout is
  electrical input, including the winding's resistive heat.
- **Friction and drag:** viscous pin friction, viscous track friction, and the
  same air drag on the links as the first simulator.
- **Time step:** 2 ms, against 1 ms in the first simulator, so it keeps up in real
  time. The actuator's stiff electrical damping is integrated exactly.

## Swing-up of the CAD machine

    python slider_app.py --built 30

or double-click `run_swingup.bat`, then press **U**. This loads the machine drawn in
`../cad` (`built.py` reads its masses and lengths from `cad/dimensions.txt`) with
link 2 hung 30 mm from its middle; give 0, 10 or 20 for the other holes.

`swingup.py` pumps link 1 the way a child works a swing. Link 2 hangs from joint 2
with the carriage below the pivot. The carriage slides up as link 1 passes the
bottom and back down as link 1 turns round, each stroke centred on that moment by
running a simple-pendulum model of link 1 half a stroke ahead. Above the energy
that reaches the top it stops, and it pumps in reverse to shed any excess.

In simulation, from a 3 degree push at 3.7 V:

| Link 2 hung from | Stroke | Link 1 reaches the top after |
|---|---|---|
| 30 mm off its middle | 79 mm | about 26 s |
| its middle | 36 mm | about 60 s |

It still works with the carriage 10 g heavy, its centre 3 mm off the rail, or a
quarter of the assumed joint friction. Known limits:

* **Friction.** At four times the assumed joint friction (0.1 mN m s/rad, a guess)
  the swing no longer grows from a small push. Measure the real bearings.
* **It needs link 1's angle and speed,** which the planned electronics do not
  measure yet.
* **The energy estimate trusts the drawings.** If link 1's real balance is 0.8
  instead of 0.9 it stops pumping short of the top.
* **It does not balance at the top.** Holding link 1 upright with this layout
  tolerates well under one degree of error, so link 1 pauses near the top and
  comes back down, or goes over.

`python -m unittest test_swingup` checks the above (about 80 s).

## Tilting sliding-mass pendulum (separate simulator)

```
python tilt_app.py
```

or double-click `run_tilt.bat`. The sliding-mass mechanism is mounted on a board that
a slow motor turns about a horizontal axis. Leaning the board back by an angle φ
leaves only g·cos φ in the plane the links swing in, so every period stretches by
1/√cos φ: 1.4 times at 60°, 2 times at 75°, 3.4 times at 85°.

The world axes are +X into the page, +Y left and +Z up. Joint 1 turns about +Y.
Positive φ leans the top away from the viewer.

| Link | What it is | Turned by |
| --- | --- | --- |
| Ground | two posts | |
| Link 1 | the frame (board) | the tilt motor, at joint 1 |
| Links 2 and 3 | the swinging links (1-3 of them) | nothing |
| Slug | slides along link 3 by default | the slug's motor |

All the sliding-mass controls above still work, with these added:

| Input | Action |
| --- | --- |
| ↑ / ↓ | Tilt back / forward while held |
| "Target" slider | Go to a tilt angle, from -90° to +90° |
| 0 | Return to upright |
| V | View square-on to the board, or as seen from the front |

S saves to `tilt_config.json`. Files saved by `slider_app.py` open here too, with the
default frame and tilt motor.

**Model** (`tilt.py`)
- The tilt is a full degree of freedom, not just a change of g. The swing feels
  centrifugal force up and down the board, and joint 1 feels the weight, Coriolis
  torque and changing inertia of the links. "Load on joint 1" shows the torque that
  the tilt motor must hold or lift.
- `test_tilt.py` checks the equations against a separate calculation that places
  point masses in 3D.
- The frame is a rectangular board. With its axis pin at 50% it is balanced and only
  adds inertia to joint 1. The links stack in front of it with 2 mm gaps.
- The tilt drive uses the same gearmotor model as the slug, with torque and angle in
  place of force and travel. The default is a self-locking worm gearmotor, so it holds
  any tilt without power. Its figures are rough estimates: check a datasheet.
- A servo ramps to the target at "Tilt speed", then cuts the power once the gears
  hold. It stops within 1° of the target.
- Not modelled: air drag from the tilting motion itself, the links or board hitting
  the ground, and pin friction that depends on load. The last one matters for a
  real build: near flat, the links' weight rests sideways on their pins while
  gravity in the plane is at its weakest, so dry friction could stop the swing.

## Two sliders

`python twoslider_app.py` (or `run_twoslider.bat`) runs a second layout, modelled in
`twoslider.py`. Link 2's pin rides a block that slides along link 1, and the slug
slides along link 2 as before. Both links are pinned at their middles and carry equal
weights in their ends, so with the block on joint 1 and the slug on joint 2 everything
is balanced. Moving the block makes link 1 heavy on one side; moving the slug does the
same to link 2.

| Control | Does |
|---|---|
| Left / right arrows | Slug along link 2 |
| Up / down arrows | Link 2's pin along link 1 |
| Hold left click | Mouse left-right moves the slug, up-down moves the block |
| 1, 2 | Auto spin link 1, link 2: the weight is held on the falling side |
| Z | Send both sliders back to their balance points |

This is the idealized wooden model with two "Rack 30:1" drives. The block's rail
motor, its wiring and any clash between the links are not modelled.
