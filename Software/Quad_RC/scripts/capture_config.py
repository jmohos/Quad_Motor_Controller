"""Capture a board's complete configuration into a replayable .cfg file.

The file is a list of console commands, so restoring a board is a paste:
open the console, paste the file, check it, then 'cfg save'. Comments are
'#' lines, which the console ignores.

    python scripts/capture_config.py COM8              read a live board
    python scripts/capture_config.py --from show.txt   parse a saved 'cfg show'
    options: --name lion   --note "bench fixture, wiper on M1"   --out FILE

The serial port must be free - close any open monitor first.
Writes configs/station_<id>_<name>.cfg unless --out is given.
"""

import argparse
import datetime
import os
import re
import sys
import time

# Station programs defined in src/animation/Stations.cpp. A station not listed
# here is captured as station_<id>.cfg until it gets a name.
STATION_NAMES = {3: "generator", 4: "crane", 5: "plant", 6: "robot", 7: "cheer_meter", 8: "lion", 9: "sign_flipper", 20: "volcano"}

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CFG_LINE = re.compile(r"^([a-z][a-z0-9]*\.?[a-z0-9]*)\s*=\s*(\S+)")


def read_board(port):
    import serial  # pyserial ships with PlatformIO's Python

    with serial.Serial(port, 115200, timeout=0.2) as s:
        s.dtr = True
        time.sleep(0.6)  # the banner prints on attach
        s.reset_input_buffer()

        def cmd(c, wait=1.5):
            s.write((c + "\r").encode())
            end, out = time.time() + wait, b""
            while time.time() < end:
                out += s.read(4096)
            return out.decode(errors="replace")

        return cmd("ver", 0.8), cmd("cfg show")


def parse_show(text):
    values = []
    for line in text.splitlines():
        m = CFG_LINE.match(line.strip())
        if m:
            values.append((m.group(1), m.group(2)))
    return values


def parse_ver(text):
    # The banner/ver line: "<name> v<digits>...". A setting such as
    # "m1.jog = vel" must not pass for it.
    for line in text.splitlines():
        if re.search(r"\sv\d", line) and "=" not in line:
            return line.strip()
    return "unknown"


def render(values, ver, name, note):
    vals = dict(values)
    station = vals.get("station", "?")
    title = f"Station {station}" + (f" ({name.replace('_', ' ')})" if name else "")
    out = [
        f"# {title} - captured configuration",
        f"# Captured {datetime.date.today().isoformat()} from firmware {ver}",
    ]
    if note:
        out.append(f"# {note}")
    out += [
        "#",
        "# Restore: open the console, paste this whole file, check 'cfg show',",
        "# then 'cfg save' and 'reboot' (motor/encoder types apply at boot).",
        "# Nothing persists until that save.",
        "# NOTE: invert/encinvert record how THIS board's motors and magnets are",
        "# wired - re-verify each with 'jog mN duty 20' before closed-loop moves.",
        "",
    ]
    group = None
    for key, val in values:
        g = key.split(".")[0] if "." in key else "station"
        if g != group:
            group = g
            label = {"station": "Station", "m1": "Motor 1", "m2": "Motor 2",
                     "s3": "Servo 3", "s4": "Servo 4"}.get(g, g)
            out += ["", f"# --- {label} ---"] if out[-1] else [f"# --- {label} ---"]
        out.append(f"cfg set {key} {val}")
    return "\n".join(out) + "\n"


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", nargs="?", help="serial port of the board, e.g. COM8")
    ap.add_argument("--from", dest="src", help="parse a saved 'cfg show' text file instead")
    ap.add_argument("--name", help="station name for the file (default: known program name)")
    ap.add_argument("--note", help="one line describing this build")
    ap.add_argument("--out", help="output file (default: configs/station_<id>_<name>.cfg)")
    a = ap.parse_args()

    if a.src:
        with open(a.src, encoding="utf-8", errors="replace") as f:
            show = f.read()
        ver = parse_ver(show)
    elif a.port:
        ver_text, show = read_board(a.port)
        ver = parse_ver(ver_text)
    else:
        ap.error("give a serial port or --from FILE")

    values = parse_show(show)
    if not values or "station" not in dict(values):
        sys.exit("no 'cfg show' output found - is the port right and the console idle?")

    station = int(dict(values)["station"])
    name = a.name or STATION_NAMES.get(station, "")
    out = a.out or os.path.join(
        ROOT, "configs", f"station_{station}" + (f"_{name}" if name else "") + ".cfg")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, "w", encoding="utf-8", newline="\n") as f:
        f.write(render(values, ver, name, a.note))
    try:
        shown = os.path.relpath(out, ROOT)
    except ValueError:  # output on another drive (Windows)
        shown = out
    print(f"wrote {shown} ({len(values)} settings, station {station})")


if __name__ == "__main__":
    main()
