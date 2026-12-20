# Inverted pendulum

A 2D simulator for a chain of 1-5 wooden links, driven by a DC motor at the base.

```
pip install -r requirements.txt
python app.py
```

On Windows you can instead double-click `run.bat`, which also installs the
requirements the first time.

Hold the **left mouse button** to power the motor. Link 1 turns toward the
cursor, with voltage proportional to the angle between them (full voltage at 45°
or more). Release to cut power and let it coast.

| Key | Action |
| --- | --- |
| Space | Pause |
| R | Reset to nearly upright |
| S | Save the current design to `config.json` |

Reopen a saved design with `python app.py config.json`.

## Designing a structure

The sliders change the simulation live. Pins are placed along each link from its
tail (0%) to its head (100%):

- **Parent pin**: where the link attaches to the one before it (or to the base).
- **Child pin**: where the next link attaches to it.

The **gravity** figure beside each link is the peak torque that gravity exerts
about its parent pin, counting everything it carries. Positive means top-heavy
(it wants to fall over), negative means it stands up by itself, and near zero
means balanced like a mobile. **Max to hold** is link 1's figure: the most torque
the motor needs to hold still in any pose. The other joints are free hinges, so
they pass no torque back to the motor. Less imbalance means a smaller motor.

## Model

- Each link is a rigid hardwood bar (700 kg/m³), 2 cm wide and 1 cm deep. Pins
  have no mass, and pin holes are ignored.
- Links pass in front of each other, with no collisions.
- The motor is ideal: `torque = k * current`, `current = (V - k * speed) / R`.
  `k` and `R` come from the stall torque, no-load speed and rated voltage (6 V).
  Inductance, rotor inertia and gear friction are ignored, so a real geared motor
  will coast less freely. Unpowered means open circuit, so no back-EMF braking.
- Every joint has a little viscous friction.
- Time step is 1 ms: RK4 for gravity and inertia, with motor and friction terms
  integrated exactly so that short, light links stay stable.

`physics.py` has no graphics dependency, so it can be reused for control design.
Run the checks with `python test_physics.py`.
