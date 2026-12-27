#!/usr/bin/env python3
"""Small Inkscape-compatible wrapper for latex `svg` package.
It accepts the subset of Inkscape CLI arguments used by svg.sty and converts
SVG to PDF with CairoSVG.  This lets the report include the MATLAB-exported
SVG figures directly in LaTeX.
"""
import os
import sys

import cairosvg


def main():
    args = sys.argv[1:]
    if "--version" in args or "-v" in args:
        print("Inkscape 1.2")
        return 0
    svg = None
    out = None
    for i, a in enumerate(args):
        if a.lower().endswith(".svg") and os.path.exists(a):
            svg = a
        if a.startswith("--export-filename="):
            out = a.split("=", 1)[1].strip('"')
        elif a == "--export-filename" and i + 1 < len(args):
            out = args[i + 1].strip('"')
        elif a.lower().endswith(".pdf") and out is None:
            out = a.strip('"')
    if svg is None:
        print("inkscape-wrapper: no SVG input", file=sys.stderr)
        return 2
    if out is None:
        out = os.path.splitext(svg)[0] + ".pdf"
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    cairosvg.svg2pdf(url=svg, write_to=out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
