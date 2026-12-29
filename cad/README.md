# Printed two-axis pendulum

A roughly half-scale, unpowered version of the sliding-mass pendulum's two swinging links,
for trying out joints and measuring real friction. It clamps to a table edge and
swings in front of it. Sized for a Creality K1C (220 × 220 × 250 mm).

![The assembly](images/angled.png)

## Parts

| Print | Qty | Notes |
| --- | --- | --- |
| `fit_test` | 1 | Print first: bearing pockets of 22.0, 22.1 and 22.2 mm (1, 2, 3 dots) |
| `bracket` | 1 | Front face down |
| `link_2` | 1 | Flat, counterweight boss facing up, turned 45° to fit the bed |
| `link_3` | 1 | Flat, holes for the screw heads facing up |
| `axle_long`, `axle_short` | 1 each | Flange down |
| `cap` | 2 | Nut trap facing up |
| `spacer_inner`, `spacer_outer` | 1 each | |

Files in `stl/` are already in the right orientation and need no supports. Start with
0.2 mm layers and 4 walls.

Also needed: seven 608 bearings (three in the joints, four in the counterweight), one M3 × 30 and one
M3 × 20 socket-head screw, two M3 nuts, and a clamp or two wood screws.

**Bearings.** The 2RS rubber seals and grease drag far more than the bearing itself.
For the swinging joints, prise the seals out with a pin, rinse out the grease with
isopropyl alcohol or degreaser, dry them, and add at most a drop of light oil.

## Fit

The pockets are 22.1 mm. If another size on the fit test grips better, change `pocket`.
`axle_short` should slide into a bearing by hand; if not, change `pin_dia`.

## Assembly

1. Bracket, from the back: bearing, both spacers (small one inside the large one), bearing.
2. Joint 1: M3 × 30 through link 2's plain end, then the long axle, from the front.
   Close it with a cap and nut at the back.
3. Press a bearing into the other end of link 2, and the four spares into the
   counterweight, all from the front.
4. Joint 2: M3 × 20 through one of link 3's holes, then the short axle, through that
   bearing. Close it with a cap and nut at the back.

Tighten until the inner rings no longer slip on the axle, and no more.

Link 3's holes are 0, 10, 20 and 30 mm from its middle, and its end pockets take spare
bearings as ballast. `python check_prints.py` predicts the period of each combination.

## Changing sizes

Open `two_axis_pendulum.SLDASM`, go to Tools > Equations, edit a variable and rebuild
(Ctrl+Q). The assembly drives the parts, so change sizes there, not in the part files.

| Variable | Default | Meaning |
| --- | --- | --- |
| `link2_length` | 150 mm | Between joint 1 and joint 2 |
| `link3_length` | 150 mm | Overall |
| `counterbalance` | 0.9 | Turning moment of link 2's far side ÷ its loaded side |
| `cw_bearings` | 4 | Spare 608s in the counterweight, 1-6 |
| `ballast_bearings` | 0 | Spare 608s in link 3: 0, 1 (tail) or 2 (both ends) |
| `print_density` | 0.75 g/cm³ | As printed |
| `thick`, `bar`, `boss`, `pin_step`, `pocket`, `pin_dia` | | Cross-section, pin spacing and fits |

The counterweight arm (`cw_arm`) is solved from these, counting link 2, joint 2 and all of
link 3 as hanging at joint 2. Fewer bearings give a longer arm. Two checks to watch:

- `bed_need` must stay under 220 (link 2 printed corner to corner).
- `swing_gap` must stay above 3 (link 3 clearing the counterweight).

**Get the balance right.** `print_density` depends on your slicer settings. Print and
weigh link 3, then change `print_density` until `link3_mass` matches, before printing
link 2.

Then save everything and rewrite the print files:

```
powershell -ExecutionPolicy Bypass -File build.ps1 -Mode export
```

`check_prints.py` reads its sizes from `dimensions.txt`, so copy your changes there too.

## The assembly

Joints 1 and 2 turn freely, so you can drag the links. Everything else is locked to the
part it is fastened to. To get the saved pose back, close without saving and reopen.
Link 3 hangs from its 20 mm hole. For another hole, edit the mate "Centre link_3 in
axle_short".

## Rebuilding from scratch

`powershell -ExecutionPolicy Bypass -File build.ps1` recreates every part from
`dimensions.txt`. **It overwrites the parts and assembly here**, including sizes changed
in SolidWorks. Add `-Mode test -Out <another folder>` to also try 20 poses and several
sizes.
