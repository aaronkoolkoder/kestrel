#!/usr/bin/env python3
"""Packs the simulator and every flight into one file, sim/out/kestrel_simulator.html, to open on any phone or computer."""
import re
from pathlib import Path
here = Path(__file__).resolve().parent
page = (here / "index.html").read_text(encoding="utf-8")
flights = "\n".join(p.read_text(encoding="utf-8") for p in sorted((here / "flights").glob("*.js")))
def put(m):
    text = flights if m[1] == "flights/list.js" else (here / m[1]).read_text(encoding="utf-8")
    return "<script>\n" + text.replace("</script", "<\\/script") + "\n</script>"
out = here.parent / "out" / "kestrel_simulator.html"
out.parent.mkdir(exist_ok=True)
out.write_text(re.sub(r'<script src="([^"]+)"></script>', put, page), encoding="utf-8")
print(out, round(out.stat().st_size / 1e6, 2), "MB")
