"""Checks the exported STLs (closed, on the bed, fit a K1C) and predicts swing periods."""

from pathlib import Path

import numpy as np

from equations import load as load_sizes

HERE = Path(__file__).parent
BED = (220, 220, 250)
SIZE = load_sizes()  # dimensions.txt; differs from the parts if you changed them in SolidWorks
PLA = SIZE["print_density"] * 1e3  # kg/m^3, as printed
BEARING = SIZE["bearing_mass"] * 1e-3  # kg
G = 9.81


def load(path):
    data = path.read_bytes()
    n = int(np.frombuffer(data, "<u4", 1, 80)[0])
    rows = np.frombuffer(data, np.dtype([("f", "<f4", 12), ("a", "<u2")]), n, 84)
    return rows["f"][:, 3:].reshape(-1, 3, 3).astype(float)


def closed(tri):
    """Every directed edge must be matched by its reverse."""
    p = np.round(tri * 1e4).astype(int)
    edges = {}
    for t in p:
        for k in range(3):
            a, b = tuple(t[k]), tuple(t[(k + 1) % 3])
            edges[a, b] = edges.get((a, b), 0) + 1
    return all(edges.get((b, a)) == c for (a, b), c in edges.items())


def flat_properties(tri):
    """(volume, centre, second moment about the vertical axis through it) in mm."""
    vol = np.einsum("ij,ij->i", tri[:, 0], np.cross(tri[:, 1], tri[:, 2])) / 6
    V = vol.sum()
    c = (vol[:, None] * tri.sum(1) / 4).sum(0) / V
    s = tri.sum(1)
    second = (vol[:, None] * ((tri**2).sum(1) + s**2)).sum(0) / 20
    return V, c, second[0] + second[1] - V * (c[0] ** 2 + c[1] ** 2)


def period(parts, pin):
    """Small-swing period about `pin` of (mass, x, inertia) parts on the link's axis."""
    moment = sum(m * (x - pin) for m, x, _ in parts) * 1e-3
    inertia = sum(i + m * ((x - pin) * 1e-3) ** 2 for m, x, i in parts)
    return np.inf if abs(moment) < 1e-7 else 2 * np.pi * np.sqrt(inertia / (G * abs(moment)))


props = {}
for path in sorted((HERE / "stl").glob("*.[sS][tT][lL]")):
    tri = load(path)
    size = tri.max((0, 1)) - tri.min((0, 1))
    V, c, I = flat_properties(tri)
    c = c - tri.min((0, 1))
    props[path.stem] = V, c, I
    flat = tri.reshape(-1, 3)[:, :2]  # try the part turned on the bed as well
    turns = np.radians(np.arange(0, 90, 5))
    fits = [max(np.ptp(flat @ (np.cos(a), np.sin(a))), np.ptp(flat @ (-np.sin(a), np.cos(a)))) for a in turns]
    ok = closed(tri) and min(fits) <= BED[0] and size[2] <= BED[2]
    turn = "" if fits[0] <= BED[0] else f"  turned {np.degrees(turns[np.argmin(fits)]):.0f} deg on the bed: {min(fits):.0f} mm"
    print(f"{path.stem:13s} {'OK ' if ok else 'BAD'} {size.round(1)} mm  {V * PLA * 1e-6:5.1f} g{turn}")

arm, length, half = SIZE["cw_arm"], SIZE["link2_length"], SIZE["link3_length"] / 2
end = SIZE["link3_half"]

# How far flat facets eat into a bearing pocket (vertices lie on the true circle).
tri = load(next((HERE / "stl").glob("link_2.*")))
pts = np.unique((tri.reshape(-1, 3) - tri.min((0, 1)))[:, :2].round(3), axis=0)
at = (arm + SIZE["boss"] / 2 + length, SIZE["boss"] / 2)
near = pts[np.abs(np.hypot(*(pts - at).T) - SIZE["pocket"] / 2) < 0.1]
centre = np.linalg.lstsq(np.c_[2 * near, np.ones(len(near))], (near**2).sum(1), rcond=None)[0][:2]
radius, n = np.hypot(*(near - centre).T).mean(), len(near)
print(f"bearing pocket: {2 * radius:.3f} mm across corners, {n} facets,"
      f" {2 * radius * (1 - np.cos(np.pi / n)):.3f} mm tighter across flats")

kg = PLA * 1e-9
V, c, I = props["link_3"]
bar3 = (V * kg, c[0] - half, I * kg * 1e-6)
ring = lambda x: (BEARING, x, BEARING * (0.011**2 + 0.004**2) / 2)
print("\nLink 3 small-swing period (s) with link 2 held still")
print("pin hole   no ballast   bearing in tail   bearing in both")
for pin in (0, SIZE["pin_step"], SIZE["pin_2"], SIZE["pin_3"]):
    sets = [bar3], [bar3, ring(-end)], [bar3, ring(-end), ring(end)]
    print(f"{pin:5.0f} mm " + "".join(f"{period(s, pin):13.2f}" for s in sets))
V, c, I = props["link_2"]
hung = bar3[0] + (SIZE["joint2_mass"] - SIZE["bearing_mass"]) * 1e-3
link2 = [(V * kg, c[0] - arm - SIZE["boss"] / 2, I * kg * 1e-6), ring(length), (hung, length, 0)]
weights = [ring(-arm)] * int(SIZE["cw_bearings"])
print(f"Link 2 period: {period(link2 + weights, 0):.2f} s (link 3 counted as a point at joint 2)")
