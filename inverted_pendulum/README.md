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
