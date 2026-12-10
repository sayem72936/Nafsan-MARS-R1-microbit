#!/usr/bin/env python3
"""Builds NafsanMars_Controller.html - the phone app of NAFSAN MARS R1 (micro:bit edition).

Web Bluetooth app: open it in Chrome on Android (or Bluefy on iPhone), tap CONNECT, pick your
"BBC micro:bit". It sends the one-letter commands of MakeCode/robot.ts. Run:  python build_app.py
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "Common"))
import mb_app  # noqa: E402

H = lambda t, c, cls="": {"text": t, "hold": c, "cls": cls}          # drive while held  # noqa: E731
T = lambda t, c, cls="purple", st=None: {"text": t, "tap": c, "cls": cls, "status": st}  # noqa: E731

CFG = {
    "title": "NAFSAN MARS R1", "sub": "6-wheel rocker-bogie rover · micro:bit edition", "accent": "#e65100",
    "tele": "Eyes -- cm",
    "items": [
        ("row", [H("↖", "G", "big"), H("▲", "F", "big acc"), H("↗", "I", "big")]),
        ("row", [H("⟲", "L", "big acc"), T("■", "S", "big red"), H("⟳", "R", "big acc")]),
        ("row", [H("↙", "H", "big"), H("▼", "B", "big acc"), H("↘", "J", "big")]),
        ("slider", {"id": "spd", "label": "Speed", "min": 1, "max": 10, "value": 7, "cmd": "#", "digit": True,
                    "sendOnConnect": True}),
        ("row", [T("MAX SPEED", "q", "grey")]),
        ("sec", "Mast camera head"),
        ("row", [T("◀ LOOK", "P", "cyan"), T("LOOK ▲", "U", "cyan"), T("LOOK ▶", "O", "cyan")]),
        ("row", [T("CENTRE", "N", "cyan"), T("LOOK ▼", "u", "cyan"), T("PANORAMA", "K", "cyan", "Panorama")]),
        ("sec", "Rover"),
        ("row", [{"text": "HORN", "hold": "V", "up": "v", "cls": "green"},
                 T("ALL STOP", "D", "red", "Everything stopped")]),
        ("sec", "Modes"),
        ("row", [T("MANUAL", "M", "grey", "Manual"), T("AUTO EXPLORE", "A", "grey", "Auto explore"),
                 T("CALIBRATE", "C", "grey", "Calibrate: every servo at its centre")]),
    ],
    "note": "Held arrows drive, release = stop. Android: Chrome · iPhone: Bluefy browser.<br>"
            "micro:bit buttons: A = calibrate · B = panorama · A+B = auto explore",
}

if __name__ == "__main__":
    out = os.path.join(HERE, "NafsanMars_Controller.html")
    mb_app.build(CFG, out)
    mb_app.screenshot(out, os.path.join(HERE, "..", "Images", "phone_app.png"), 1500)
