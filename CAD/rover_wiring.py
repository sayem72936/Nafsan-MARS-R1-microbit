#!/usr/bin/env python3
"""Draws Images/mars_wiring_diagram.svg and .png - NAFSAN MARS R1, micro:bit edition.

Run:  python rover_wiring.py      (the PNG needs Chrome or Edge, the SVG does not)
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import mb_wiring  # noqa: E402

ROOT = os.path.dirname(HERE)
CFG = {
    "title": "NAFSAN MARS R1",
    "servos": [("S1", ("FRONT-LEFT", "steering")), ("S2", ("FRONT-RIGHT", "steering")),
               ("S3", ("REAR-LEFT", "steering")), ("S4", ("REAR-RIGHT", "steering")),
               ("S5", ("MAST", "pan")), ("S6", ("MAST", "tilt"))],
    "motors": [("M1", ["LEFT FRONT", "LEFT MIDDLE"]), ("M2", ["RIGHT FRONT", "RIGHT MIDDLE"]),
               ("M3", ["LEFT REAR"]), ("M4", ["RIGHT REAR"])],
    "sonar": "HC-SR04P (eyes, in the mast head)",
    "buck_amps": "5 A",
    "buck": "5 V buck converter (5 A, e.g. XL4015)",
    "map_title": "WHICH PART IS WHICH",
    "map_lines": ["Rover seen from above, mast at the front right:",
                  "  steering  FL S1 · FR S2 · RL S3 · RR S4",
                  "  mast      PAN S5 · TILT S6",
                  "Motors: M1 = left front + left middle (parallel),",
                  "  M2 = right front + right middle, M3 = left rear, M4 = right rear.",
                  "  Red motor wires on OUT1 / OUT3. A wheel turns backwards: swap its 2 wires.",
                  "HC-SR04P: VCC → 3V, TRIG → P1, ECHO → P2, GND → GND"],
}

if __name__ == "__main__":
    mb_wiring.draw(CFG, os.path.join(ROOT, "Images", "mars_wiring_diagram.svg"),
                   os.path.join(ROOT, "Images", "mars_wiring_diagram.png"))
