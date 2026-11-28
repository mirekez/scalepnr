#!/usr/bin/env python3
"""Deterministic package pin allocation for boardless full-flow examples."""
import argparse
import csv
import json
import math
import random
import re
from pathlib import Path


def constraints(design, top, clock, period, pins):
    return clock_constraints(design, top, {clock: period}, pins)
# Generate constraints for the single-clock boardless examples.
# Called by main and ConstraintsTest.generate.


def clock_constraints(design, top, clocks, pins, layout=None):
    module = design["modules"][top]
    ports = module["ports"]
    for clock, period in clocks.items():
        if not math.isfinite(period) or period <= 0:
            raise ValueError("clock period must be positive and finite")
        if clock not in ports or ports[clock]["direction"] != "input" or len(ports[clock]["bits"]) != 1:
            raise ValueError("clock must name a scalar input port")
    # Do not let an unsupported hard macro disappear silently in db2fasm.
    supported = re.compile(r"(?:LUT[1-6]|FDRE|FDSE|FDCE|FDPE|IBUF|OBUF|BUFG|VCC|GND)")
    unsupported = sorted({c["type"] for c in module["cells"].values()
                          if not supported.fullmatch(c["type"])})
    if unsupported:
        raise ValueError(f"unsupported mapped primitives: {', '.join(unsupported)}")
    usable = sorted((p for p in pins if p["site"].startswith("IOB_")
                     and "IOB33" in p["tile"] and p["pin_function"].startswith("IO_")),
                    key=lambda p: p["pin"])
    if layout == "random":
        random.Random(314159).shuffle(usable)
    elif layout in ("tight", "bangle"):
        usable.sort(key=lambda p: int(p["site"].split("Y")[1]))
    elif layout is not None:
        raise ValueError(f"unknown I/O layout {layout}")
    clock_pins = [p for p in usable if "MRCC" in p["pin_function"] and
                  (layout not in ("tight", "bangle") or p["tile"].startswith("LIOB33"))][:len(clocks)]
    if len(clock_pins) < len(clocks):
        raise ValueError("package has too few MRCC clock input pins")
    names = []
    for name, port in sorted(ports.items()):
        if port["direction"] not in ("input", "output"):
            raise ValueError(f"boardless examples require unidirectional ports: {name}")
        if not re.fullmatch(r"[A-Za-z_][A-Za-z_0-9]*", name):
            raise ValueError(f"unsafe Tcl port name: {name}")
        if name in clocks:
            continue
        offset = port.get("offset", 0)
        names.extend([name] if len(port["bits"]) == 1 and not offset else
                     [f"{name}[{i}]" for i in range(offset, offset + len(port["bits"]))])
    remaining = [p for p in usable if p not in clock_pins]
    if len(names) > len(remaining):
        raise ValueError(f"{len(names) + len(clocks)} ports exceed {len(usable)} available I/O pins")
    if layout in ("tight", "bangle"):
        west = iter(p for p in remaining if p["tile"].startswith("LIOB33"))
        east = iter(p for p in remaining if p["tile"].startswith("RIOB33"))
        assignments = []
        for name in names:
            output = ports[name.split("[")[0]]["direction"] == "output"
            pin = next(east if output and layout == "tight" else west, None)
            if pin is None:
                raise ValueError(f"too few bonded pins for {name} in the {layout} layout")
            assignments.append((name, pin))
    else:
        assignments = zip(names, remaining)
    lines = ["# Boardless test pinout: NOT a board programming constraint file."]
    lines.extend(f"create_clock -name {clock} -period {period:g} [get_ports {{{clock}}}]"
                 for clock, period in clocks.items())
    for name, pin in [*zip(clocks, clock_pins), *assignments]:
        if not re.fullmatch(r"[A-Z]+[0-9]+", pin["pin"]):
            raise ValueError("invalid package pin name")
        lines += [f"set_property IOSTANDARD LVCMOS33 [get_ports {{{name}}}]",
                  f"set_property PACKAGE_PIN {pin['pin']} [get_ports {{{name}}}]"]
    return "\n".join(lines) + "\n"
# Allocate one MRCC for each clock and a distinct package pin for every port bit.
# Called by constraints and the synthesized routing suite.
# Each port has its own name, width and pin assignment to validate and emit.


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("design", type=Path)
    parser.add_argument("top")
    parser.add_argument("clock")
    parser.add_argument("period", type=float)
    parser.add_argument("pins", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    with args.pins.open() as stream:
        pins = list(csv.DictReader(stream))
    args.output.write_text(constraints(json.loads(args.design.read_text()), args.top,
                                      args.clock, args.period, pins))


if __name__ == "__main__":
    main()
