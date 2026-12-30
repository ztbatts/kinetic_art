# Printed two-axis pendulum

A roughly half-scale version of the sliding-mass pendulum. It clamps to a table edge and
swings in front of it. Sized for a Creality K1C (220 × 220 × 250 mm).

The sliding mass is a self-contained carriage: battery, motor and electronics drive
themselves along a rack on link 2, so no wires cross the slide or the joints. It moves
99 mm at up to about 150 mm/s, equally far either side of joint 2. Nothing here has been printed or run yet.

| Link | What it is | Joint to the link before it |
| --- | --- | --- |
| 0 | Base: the bracket | |
| 1 | Counterweighted link | Joint 1, turns |
| 2 | Rail, hung from its middle | Joint 2, turns |
| 3 | The carriage | Joint 3, slides |

![The assembly](images/angled.png)

## Parts

| Print | Qty | Notes |
| --- | --- | --- |
| `fit_test` | 1 | Print first: bearing pockets of 22.0, 22.1 and 22.2 mm (1, 2, 3 dots) |
| `link_0` | 1 | The bracket. Front face down |
| `link_1` | 1 | Flat, counterweight boss facing up, turned 45° to fit the bed |
| `link_2` | 1 | Rail. Narrow face down, rack slot facing up |
| `link_3` | 1 | Carriage. Open pockets down, hooked lips up |
| `lid` | 1 | Pad facing up |
| `axle_long`, `axle_short` | 1 each | Flange down |
| `cap` | 2 | Nut trap facing up |
| `spacer_inner`, `spacer_outer` | 1 each | |

Files in `stl/` are already in the right orientation and need no supports. Start with
0.2 mm layers and 4 walls.

### To buy

| Part | Qty | Notes |
| --- | --- | --- |
| 608 bearing | 10 | Three in the joints, seven in the counterweight |
| [Pololu 5161](https://www.pololu.com/product/5161) | 1 | 50:1 HP 6 V micro gearmotor, encoder with side connector |
| 6-pin JST SH cable | 1 | For the encoder connector |
| [McMaster 2662N312](https://www.mcmaster.com/2662N312/) | 1 | Acetal pinion, module 0.5, 16 teeth, 3 mm bore. Buy a spare |
| [McMaster 2662N55](https://www.mcmaster.com/2662N55/) | 1 | Acetal rack, module 0.5, 4 mm wide, 250 mm: enough for two |
| [Pololu 2990](https://www.pololu.com/product/2990) | 1 | DRV8838 motor driver |
| [Seeed XIAO ESP32C3](https://wiki.seeedstudio.com/XIAO_ESP32C3_Getting_Started/) | 1 | Wireless controller with a lithium charger |
| [Pololu 2810](https://www.pololu.com/product/2810) | 1 | On/off switch |
| 14500 lithium cell | 1 | Still to be chosen. Protected, with wires already attached, up to 53 mm long |
| M3 × 30, M3 × 20 socket-head screw | 1 each | Joints, with two M3 nuts |
| M3 × 8 socket-head screw | 4 | Two stops, two for the lid. They cut their own threads |

Also a clamp or two wood screws for the bracket, a 100 µF 10 V capacitor, two 200 kΩ resistors, a little glue, and thin foam tape.

**Battery safety.** Use a protected cell and never solder to a bare one. The XIAO charges at
up to 380 mA, so check that your cell allows it. Do not charge it unattended.
Unplug the cell before soldering anything.

**Bearings.** The 2RS rubber seals and grease drag far more than the bearing itself.
For the swinging joints, prise the seals out with a pin, rinse out the grease with
isopropyl alcohol or degreaser, dry them, and add at most a drop of light oil.

## Fit

The pockets are 22.1 mm. If another size on the fit test grips better, change `pocket`.
`axle_short` should slide into a bearing by hand; if not, change `pin_dia`.

## Assembly

1. Bracket, from the back: bearing, both spacers (small one inside the large one), bearing.
2. Joint 1: M3 × 30 through link 1's plain end, then the long axle, from the front.
   Close it with a cap and nut at the back.
3. Press a bearing into the other end of link 1, and the seven spares into the
   counterweight, all from the front.
4. Joint 2: M3 × 20 through link 2's middle hole, then the short
   axle, through that bearing. Close it with a cap and nut at the back.

Tighten until the inner rings no longer slip on the axle, and no more.

Carriage:

1. Cut the rack to 0.3 mm under `rack_length` (109 mm) and deburr it. Lay it in link 2's slot,
   teeth out. The slot's ends take the motor's push, and the gear presses the rack down, so
   a few dots of glue only stop it rattling (glue holds acetal poorly).
2. Slide the bare carriage onto the end of link 2. It must fall freely under its own weight
   but not rock; sand the lips or change `slide_gap` if not. Take it off again.
3. Fit the pinion on the motor shaft, teeth towards the motor and 1 mm from the gearbox.
   Its bore is round and the shaft is D-shaped, so a press fit alone may slip. Tap the hub
   for an M2 set screw onto the flat, or pin it. Glue holds acetal poorly.
4. Drop the motor in with its connector facing out, then the lid, with foam tape on its pad.
5. The driver stands in the bay beside the pinion. Tape the controller to the lid.
6. Tape the switch to the carriage's side, by the encoder.
7. Slide the carriage on and add the two stop screws. The battery goes in last.

Turn the motor by hand first, and feel for the pinion meshing without binding.

Link 2 also has spare holes 10, 20 and 30 mm from its middle. `python check_prints.py`
predicts the swing periods.

### How the slide holds

Link 2 is 26 mm wide at its front and 19 mm at its back, with 45° slopes between. Link 3 rides
on the front, and its two lips hook round behind the slopes, through a 19.5 mm opening. So
link 3 can slide, but not lift off, turn or tip; the only way off is past an end, and a stop
screw blocks each end. The gear pushes link 3 away from link 2, which seats the lips on the
slopes. `slide_gap` sets how far it moves out before they touch. Keep it to 0.3 mm or less:
beyond that the gear teeth start to come apart.

## Electronics

```
14500 cell ── switch (VIN, VOUT) ─┬── XIAO BAT+ pad        (charger and 3.3 V regulator)
                                  ├── motor driver VIN     (with 100 µF to ground)
                                  └── 200 k ── D1 ── 200 k ── ground   (battery voltage)
XIAO 3V3 ── motor driver VCC and encoder VCC. All grounds join, including BAT-.
```

| XIAO pin | Goes to |
| --- | --- |
| D10 | Driver ENABLE (speed, PWM) |
| D7 | Driver PHASE (direction) |
| D6 | Driver SLEEP (low lets the motor coast) |
| D2, D3 | Encoder A, B |
| D1 | Battery voltage, halved |
| D4, D5 | Free: I²C, for a motion sensor |

Driver OUT1 and OUT2 go to the motor. D0, D8 and D9 are left alone because they set how the
chip starts up. This is a wiring plan and has not been tried.

- The USB socket programs the XIAO and charges the cell. **Charging needs the switch on**,
  since the cell is disconnected when it is off. Charge current then flows backwards through
  the switch board. Its transistors should allow that, but Pololu doesn't document it: check
  with a meter first.
- Firmware should leave the motor off while USB is connected.
- The encoder only counts changes, so firmware must find a stop slowly after each start.
- Nothing yet measures the angles of links 1 and 2. A control policy needs that.

## Changing sizes

Open `two_axis_pendulum.SLDASM`, go to Tools > Equations, edit a variable and rebuild
(Ctrl+Q). The assembly drives the parts, so change sizes there, not in the part files.

| Variable | Default | Meaning |
| --- | --- | --- |
| `link1_length` | 120 mm | Between joint 1 and joint 2 |
| `link2_length` | 150 mm | Overall |
| `counterbalance` | 0.9 | Turning moment of link 1's far side ÷ its loaded side |
| `cw_bearings` | 7 | Spare 608s in the counterweight, 1-7 |
| `cell_dia`, `cell_length`, `cell_mass` | 14.4 mm, 53 mm, 20 g | The battery. The pocket follows it |
| `motor_mass`, `pinion_mass`, `electronics_mass`, `switch_mass` | 11, 0.3, 6, 0.6 g | Weigh yours and correct these |
| `slide_gap` | 0.25 mm | Each side, between link 3 and link 2. At most 0.3 |
| `print_density` | 0.75 g/cm³ | As printed |
| `thick`, `bar`, `boss` | | Link 1's cross-section |
| `pin_step`, `pocket`, `pin_dia` | | Pin holes and fits |

Link 2's cross-section and the motor's pocket are fixed, to suit the bought parts. `travel` and
`rack_length` are worked out from link 2's length and the battery.

The counterweight arm (`cw_arm`) is solved from these, counting link 1, joint 2, all of
link 2 and the carriage as hanging at joint 2. Fewer bearings give a longer arm. Two checks to watch:

- `bed_need` must stay under 220 (link 1 printed corner to corner).
- `swing_gap` must stay above 3 (link 2 clearing the counterweight).

**Get the balance right.** `print_density` depends on your slicer settings. Print and
weigh link 2, then change `print_density` until `link2_mass` matches, before printing
link 1.

Then save everything and rewrite the print files:

```
powershell -ExecutionPolicy Bypass -File build.ps1 -Mode export
```

`check_prints.py` reads its sizes from `dimensions.txt`, so copy your changes there too.

## The assembly

Joints 1 and 2 turn freely and the carriage slides between its stops, so you can drag all
three. Everything else is locked to the part it is fastened to. To get the saved pose back,
close without saving and reopen. Link 2 hangs from its middle hole. For another hole, edit
the mate "Centre link_2 in axle_short".

To place the carriage exactly, set the distance in the mate "Slide carriage along link_2"
(0 = tail stop). Its upper limit does not follow the equations: after changing link 2's
length or the battery, edit the mate and set the maximum to the new `travel`.

The gear teeth are not drawn: the rack and pinion stop at their pitch lines. The motor's
sizes are from Pololu's drawing; the thicknesses of the controller and driver, and where the
switch's slider sits, are estimates.

## Rebuilding from scratch

`powershell -ExecutionPolicy Bypass -File build.ps1` recreates every part from
`dimensions.txt`. **It overwrites the parts and assembly here**, including sizes changed
in SolidWorks. Add `-Mode test -Out <another folder>` to also try 20 poses and several
sizes.
