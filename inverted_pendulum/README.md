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
| C | Coil supply on or off |
| S | Save the current design to `config.json` |

Reopen a saved design with `python app.py config.json`. Designs saved before the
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

The starting design was found by simulating several hundred combinations. It
averages about 65 mW from a 9 V supply, and link 1 both swings and spins while
link 2 tumbles. Chaos here is fragile: doubling joint friction makes the same
design settle into a repeating pattern, and so do many other settings. If motion
looks repetitive, try lowering friction, or changing the supply voltage, the
"Push below" speed or link 2's parent pin.

At rest the magnet hangs in front of the coil, where a push has no leverage, so
the sculpture needs a flick to start.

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
