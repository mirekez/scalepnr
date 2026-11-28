#!/usr/bin/env python3
"""Synthesize each spider design once and place it under three I/O layouts."""

import argparse
import hashlib
import json
from pathlib import Path
import sys
import time

sys.path.insert(1, str(Path(__file__).resolve().parents[1]))
from run import run_placement, synthesize, validate_synthesis


LAYOUTS = ("tight", "bangle", "random")
DUAL_LAYOUTS = ("split", "shared", "random")


def expected_ports(clocks):
    dual = len(clocks) == 2
    ports = {}
    for clock in clocks:
        suffix = clock.removeprefix("clk")
        ports[clock] = (clock, False, 1)
        ports[f"data_in{suffix}"] = (clock, False, 48 if dual else 96)
        ports[f"data_out{suffix}"] = (clock, True, 48 if dual else 96)
    return ports
# Describes the bus widths, directions and clock domain of every spider port.
# Called by the synthesis and placement audits and by main() for pin constraints.
# Both independent clocks contribute a distinct set of port names.


def audit_domains(netlist, clocks):
    module = json.loads(netlist.read_text())["modules"]["top"]
    ports = module["ports"]
    expected = expected_ports(clocks)
    if set(ports) != set(expected):
        raise RuntimeError("Two-clock netlist has unexpected ports")
    for name, (_, output, width) in expected.items():
        port = ports[name]
        if len(port["bits"]) != width or port["direction"] != ("output" if output else "input"):
            raise RuntimeError(f"Invalid width or direction for {name}")
    inputs = {bit: name for name, port in ports.items() if port["direction"] == "input"
              for bit in port["bits"]}
    drivers = {bit: name for name, cell in module["cells"].items()
               for port, bits in cell["connections"].items()
               if cell["port_directions"][port] == "output" for bit in bits}
    owners = {}
    endpoints = dict.fromkeys(clocks, 0)
    for clock in clocks:
        suffix = clock.removeprefix("clk")
        reached_inputs = set()
        pending = list(ports[f"data_out{suffix}"]["bits"])
        while pending:
            bit = pending.pop()
            if bit in inputs:
                if inputs[bit] != f"data_in{suffix}":
                    raise RuntimeError(f"{clock} data depends on {inputs[bit]}")
                reached_inputs.add(bit)
                continue
            name = drivers[bit]
            if name in owners:
                if owners[name] != clock:
                    raise RuntimeError(f"Cell {name} drives both clock domains")
                continue
            owners[name] = clock
            cell = module["cells"][name]
            if cell["type"] != "$lut":
                if cell["connections"]["C"] != ports[clock]["bits"]:
                    raise RuntimeError(f"{name} is connected to the wrong clock for {clock}")
                endpoints[clock] += 1
            pending.extend(bit for port, bits in cell["connections"].items()
                           if cell["port_directions"][port] == "input" and port != "C"
                           for bit in bits)
        if not endpoints[clock] or reached_inputs != set(ports[f"data_in{suffix}"]["bits"]):
            raise RuntimeError(f"{clock} lost data inputs or registers in synthesis")
    if len(owners) != len(module["cells"]):
        raise RuntimeError("Mapped logic was unreachable from either clock domain's outputs")
    return endpoints
# Traces each output bus through its mapped cells to the expected clock and data input.
# Called by the two-clock synthesis fixture before any layout uses its netlist.


def validate_placement(metrics, metadata, layout, seed):
    io = metrics["io"]
    if io["layout"] != layout or io["seed"] != seed:
        raise RuntimeError("Placement used the wrong I/O layout")
    side = metrics["device_side"]
    sites = set()
    bits = set()
    last = side - 1
    clocks = metrics["constraints"]["clocks"]
    ports = expected_ports(clocks)
    clock_positions = {name: i for i, name in enumerate(sorted(clocks))}
    bus_edges = {port: set() for port in ports if port not in clocks}
    for pin in io["pins"]:
        x, y, slot = pin["x"], pin["y"], pin["slot"]
        if not (0 <= x <= last and 0 <= y <= last and 0 <= slot < 16
                and (x in (0, last) or y in (0, last))):
            raise RuntimeError(f"Pin is outside the package perimeter: {pin}")
        clock = ports[pin["port"]][0]
        if len(clocks) == 2 and pin.get("clock_domain") != clock:
            raise RuntimeError(f"Pin was assigned to the wrong clock domain: {pin}")
        east = (layout == "tight" and pin["output"]) or (layout == "split" and clock_positions[clock] == 1)
        if layout != "random" and x != (last if east else 0):
            raise RuntimeError(f"Pin is on the wrong edge for {layout}: {pin}")
        if layout in ("split", "shared") and y in (0, last):
            raise RuntimeError(f"Clock-specific edge uses a shared corner: {pin}")
        if layout == "random" and pin["port"] in bus_edges:
            for edge, on_edge in (("west", x == 0), ("east", x == last),
                                  ("south", y == 0), ("north", y == last)):
                if on_edge:
                    bus_edges[pin["port"]].add(edge)
        sites.add((x, y, slot))
        bits.add((pin["port"], pin["bit"], pin["output"]))
    expected = {(name, bit, output) for name, (_, output, width) in ports.items() for bit in range(width)}
    if bits != expected or len(sites) != len(io["pins"]) or len(sites) != len(expected):
        raise RuntimeError("Missing, duplicated or overlapping package pins")
    if layout == "random" and seed == 314159 and any(len(edges) != 4 for edges in bus_edges.values()):
        raise RuntimeError(f"The reference random layout lost perimeter coverage: {bus_edges}")
    for stage, spatial in metrics["spatial"].items():
        if (len(spatial["cell_density"]) != side**2
                or len(spatial["register_density"]) != side**2
                or sum(spatial["cell_density"]) != metadata["cells"]
                or sum(spatial["register_density"]) != metrics["registers"]
                or spatial["overflow_cells"] != 0):
            raise RuntimeError(f"Invalid or overfull {stage} density grid")
        for clock, count in metadata.get("clock_endpoints", {}).items():
            per_clock = spatial["clock_register_density"][clock]
            if len(per_clock) != side**2 or sum(per_clock) != count:
                raise RuntimeError(f"Invalid {stage} register density for {clock}")
        if "clock_endpoints" in metadata:
            grids = spatial["clock_register_density"]
            if list(map(sum, zip(*(grids[clock] for clock in clocks)))) != spatial["register_density"]:
                raise RuntimeError(f"Per-clock register counts disagree with the {stage} tile occupancy")
    if "clock_endpoints" in metadata:
        for stage in metrics["stages"]:
            if {name: row["endpoints"] for name, row in stage["clocks"].items()} != metadata["clock_endpoints"]:
                raise RuntimeError(f"Timing endpoints changed at {stage['stage']}")
# Checks every fixed package pin and both resource density grids.
# Called by main() after all placement chunks finish.
# Only the per-pin audit can catch individual duplicate and misplaced bits.


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", required=True, type=Path)
    parser.add_argument("--work", required=True, type=Path)
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument("--yosys")
    action.add_argument("--layout", choices=sorted(set(LAYOUTS + DUAL_LAYOUTS)))
    parser.add_argument("--placer", type=Path)
    parser.add_argument("--seed", type=int, default=314159)
    args = parser.parse_args(argv)
    source = args.source.resolve()
    work = args.work.resolve()
    dual = source.parent.name == "2clk"
    tier = source.parent.parent if dual else source.parent
    target = int(tier.name.removesuffix("k")) * 1000
    spec = json.loads((source.parent / "manifest.json").read_text())[source.stem]
    clocks = spec["clocks"] if dual else {"clk": spec["period_ns"]}
    if dual and (set(clocks) != {"clk_a", "clk_b"} or clocks["clk_a"] == clocks["clk_b"]):
        raise RuntimeError("Expected two distinct clock periods")
    if spec["target"] != target:
        raise RuntimeError("Manifest target does not match the size directory")
    if not 0 <= args.seed < 2**32:
        parser.error("the I/O seed must be an unsigned 32-bit integer")
    source_hash = hashlib.sha256(source.read_bytes()).hexdigest()
    metadata_path = work / "synthesis.json"
    if args.yosys:
        metadata_path.unlink(missing_ok=True)
        started = time.monotonic()
        metadata = synthesize(args.yosys, source, work)
        validate_synthesis(metadata, target)
        if dual:
            metadata["clock_endpoints"] = audit_domains(work / "netlist.json", clocks)
        metadata.update(source_sha256=source_hash, synthesis_seconds=time.monotonic() - started)
        metadata_path.write_text(json.dumps(metadata, indent=2) + "\n")
        print(f"{source.parent.relative_to(tier.parent)}/{source.stem}: {metadata['cells']} mapped cells")
        return

    if args.placer is None:
        parser.error("--layout requires --placer")
    if args.layout not in (DUAL_LAYOUTS if dual else LAYOUTS):
        parser.error(f"invalid I/O layout for {source.parent.relative_to(tier.parent)}")
    metadata = json.loads(metadata_path.read_text())
    if metadata["source_sha256"] != source_hash:
        raise RuntimeError("RTL changed after synthesis")
    placer = args.placer.resolve()
    case = work / args.layout
    case.mkdir(exist_ok=True)
    config = case / "placement_constraints.json"
    constraints = {
        "clocks": clocks,
        "io_layout": args.layout,
        "io_seed": args.seed,
        "outline_capacity": True,
    }
    if dual:
        constraints["io_clock_domains"] = {name: clock for name, (clock, _, _) in expected_ports(clocks).items()}
    config.write_text(json.dumps(constraints, indent=2) + "\n")
    (case / "inputs.json").write_text(json.dumps({
        "source_sha256": source_hash,
        "placer_sha256": hashlib.sha256(placer.read_bytes()).hexdigest(),
        "constraints_sha256": hashlib.sha256(config.read_bytes()).hexdigest(),
    }, indent=2) + "\n")
    metrics = run_placement(str(placer), work / "netlist.json", str(config), case)
    validate_placement(metrics, metadata, args.layout, args.seed)
    slacks = ", ".join(f"{name} WNS {clock['wns_ns']:.3f} ns, TNS {clock['tns_ns']:.3f} ns"
                       for name, clock in metrics["clocks"].items())
    print(f"{source.parent.relative_to(tier.parent)}/{source.stem}/{args.layout}: {metrics['runs']} chunks, {slacks}")
# Synthesizes one workload or places its netlist for one perimeter layout.
# CTest runs the synthesis fixture once before any of its three placement cases.


if __name__ == "__main__":
    main()
