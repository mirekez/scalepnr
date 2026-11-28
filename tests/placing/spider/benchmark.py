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


def validate_placement(metrics, metadata, layout, seed):
    io = metrics["io"]
    if io["layout"] != layout or io["seed"] != seed:
        raise RuntimeError("Placement used the wrong I/O layout")
    side = metrics["device_side"]
    sites = set()
    bits = set()
    last = side - 1
    for pin in io["pins"]:
        x, y, slot = pin["x"], pin["y"], pin["slot"]
        if not (0 <= x <= last and 0 <= y <= last and 0 <= slot < 16
                and (x in (0, last) or y in (0, last))):
            raise RuntimeError(f"Pin is outside the package perimeter: {pin}")
        if layout != "random" and x != (last if layout == "tight" and pin["output"] else 0):
            raise RuntimeError(f"Pin is on the wrong edge for {layout}: {pin}")
        sites.add((x, y, slot))
        bits.add((pin["port"], pin["bit"], pin["output"]))
    expected = ({("clk", 0, False)} | {("data_in", bit, False) for bit in range(96)}
                | {("data_out", bit, True) for bit in range(96)})
    if bits != expected or len(sites) != len(io["pins"]) or len(sites) != len(expected):
        raise RuntimeError("Missing, duplicated or overlapping package pins")
    for stage, spatial in metrics["spatial"].items():
        if (len(spatial["cell_density"]) != side**2
                or len(spatial["register_density"]) != side**2
                or sum(spatial["cell_density"]) != metadata["cells"]
                or sum(spatial["register_density"]) != metrics["registers"]
                or spatial["overflow_cells"] != 0):
            raise RuntimeError(f"Invalid or overfull {stage} density grid")
# Checks every fixed package pin and both resource density grids.
# Called by main() after all placement chunks finish.
# Only the per-pin audit can catch individual duplicate and misplaced bits.


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", required=True, type=Path)
    parser.add_argument("--work", required=True, type=Path)
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument("--yosys")
    action.add_argument("--layout", choices=LAYOUTS)
    parser.add_argument("--placer", type=Path)
    parser.add_argument("--seed", type=int, default=314159)
    args = parser.parse_args()
    source = args.source.resolve()
    work = args.work.resolve()
    target = int(source.parent.name.removesuffix("k")) * 1000
    spec = json.loads((source.parent / "manifest.json").read_text())[source.stem]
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
        metadata.update(source_sha256=source_hash, synthesis_seconds=time.monotonic() - started)
        metadata_path.write_text(json.dumps(metadata, indent=2) + "\n")
        print(f"{source.parent.name}/{source.stem}: {metadata['cells']} mapped cells")
        return

    if args.placer is None:
        parser.error("--layout requires --placer")
    metadata = json.loads(metadata_path.read_text())
    if metadata["source_sha256"] != source_hash:
        raise RuntimeError("RTL changed after synthesis")
    placer = args.placer.resolve()
    case = work / args.layout
    case.mkdir(exist_ok=True)
    config = case / "placement_constraints.json"
    config.write_text(json.dumps({
        "clocks": {"clk": spec["period_ns"]},
        "io_layout": args.layout,
        "io_seed": args.seed,
        "outline_capacity": True,
    }, indent=2) + "\n")
    (case / "inputs.json").write_text(json.dumps({
        "source_sha256": source_hash,
        "placer_sha256": hashlib.sha256(placer.read_bytes()).hexdigest(),
        "constraints_sha256": hashlib.sha256(config.read_bytes()).hexdigest(),
    }, indent=2) + "\n")
    metrics = run_placement(str(placer), work / "netlist.json", str(config), case)
    validate_placement(metrics, metadata, args.layout, args.seed)
    print(f"{source.parent.name}/{source.stem}/{args.layout}: {metrics['runs']} chunks, "
          f"WNS {metrics['final_wns_ns']:.3f} ns, TNS {metrics['final_tns_ns']:.3f} ns")
# Synthesizes one workload or places its netlist for one perimeter layout.
# CTest runs the synthesis fixture once before any of its three placement cases.


if __name__ == "__main__":
    main()
