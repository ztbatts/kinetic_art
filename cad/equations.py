"""Evaluates dimensions.txt outside SolidWorks."""

import math
from pathlib import Path
import re


def load(path=Path(__file__).with_name("dimensions.txt"), **changes):
    v = {}
    names = {"sqr": math.sqrt, "arcsin": math.asin}
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        line = line.split("'")[0].strip()
        if line:
            name, text = (s.strip() for s in line.split("=", 1))
            name = name.strip('"')
            text = re.sub(r'"(\w+)"', r'v["\1"]', text).replace("^", "**")
            v[name] = changes.get(name, eval(text, names, {"v": v}))
    return v


if __name__ == "__main__":
    for name, value in load().items():
        print(f"{name:18s}{value:12.4f}")
