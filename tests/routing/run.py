#!/usr/bin/env python3
"""Synthesize a placement workload and route it on the Project X-Ray Artix-7."""
import argparse
from collections import Counter, deque
import csv
import gzip
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import time

TESTS = Path(__file__).resolve().parents[1]
XRAY = TESTS / "prjxray"
sys.path.insert(0, str(TESTS))
from placing.run import constraint_tcl, yosys_quote
from prjxray.example_constraints import clock_constraints
from prjxray.pnr_compare import verify_scalepnr_stages


def mapped_clock_sinks(module, clocks):
    roots = {module["ports"][clock]["bits"][0]: clock for clock in clocks}
    buffers = {cell["connections"]["O"][0]: cell["connections"]["I"][0]
               for cell in module["cells"].values() if cell["type"] in ("BUFG", "IBUF")}
    loads = Counter()
    buffer_sinks = set()
    for cell in module["cells"].values():
        if cell["type"].startswith("FD"):
            bit, = cell["connections"]["C"]
            visited = set()
            while bit in buffers and bit not in visited:
                visited.add(bit)
                if buffers[bit] in buffers:
                    buffer_sinks.add(bit)
                bit = buffers[bit]
            if bit not in roots:
                raise ValueError("register clock does not reach a declared input")
            loads[roots[bit]] += 1
    if loads.keys() != clocks.keys():
        raise ValueError(f"declared clock without register loads: {loads}")
    return loads, sum(loads.values()) + len(buffer_sinks)
# Count the mapped registers that each declared input must clock through its buffer tree.
# Called by run_case after synthesis.
# Each register has a net identifier and a variable number of buffer connections to follow.


def routing_results(log, clocks, expected_sinks, input_cells):
    stages, runs = [], []
    sinks = 0
    final = None
    opener = gzip.open if log.suffix == ".gz" else open
    with opener(log, "rt", errors="replace") as stream:
        for line in stream:
            if "routeDesign stage report:" in line or "clock routing clocks=" in line:
                stages.append(line)
            if line.startswith("PNR_RUN complete "):
                verify_scalepnr_stages("".join(stages), expect_clock=True)
                fields = dict(re.findall(r"(\w+)=([\d./]+)", line))
                number, total = map(int, fields["run"].split("/"))
                if number != len(runs) + 1:
                    raise ValueError(f"unexpected completed run {number}")
                reports = [s for s in stages if "clock routing clocks=" in s]
                counts = dict(re.findall(r"(\w+)=(\d+)", reports[0]))
                if int(counts["clocks"]) != len(clocks) or counts["sinks"] != counts["routed"]:
                    raise ValueError(f"incomplete Clock stage in run {number}: {reports[0]}")
                sinks += int(counts["routed"])
                stage_metrics = {}
                for report in stages:
                    match = re.search(r"stage report: stage=([^,]+), .*?time=([\d.]+)s, "
                                      r"passes=(\d+), tasks=(\d+)->(\d+)", report)
                    if match:
                        name, seconds, passes, initial, remaining = match.groups()
                        stage_metrics[name] = dict(seconds=float(seconds), passes=int(passes),
                                                   initial_tasks=int(initial), remaining_tasks=int(remaining))
                runs.append(dict(number=number, total=total, cells=int(fields["cells"]),
                                 cumulative=int(fields["cumulative"]),
                                 routing_seconds=float(fields["routing_s"]), stages=stage_metrics))
                stages.clear()
            if line.startswith("PNR_COMPLETE "):
                if final is not None:
                    raise ValueError("duplicate PNR_COMPLETE")
                final = re.match(r"PNR_COMPLETE runs=(\d+) cells=(\d+)", line)
    if not runs or not final or tuple(map(int, final.groups())) != (len(runs), input_cells):
        raise ValueError(f"PnR did not complete all {input_cells} mapped cells; see {log}")
    if runs[-1]["total"] != len(runs) or runs[-1]["cumulative"] != input_cells:
        raise ValueError("last run does not cover the entire design")
    if sinks != expected_sinks:
        raise ValueError(f"routed {sinks} of {expected_sinks} mapped register and buffer clock sinks")
    return runs, sinks
# Verify completion, stage barriers, clock sink coverage and the admitted design size.
# Called by run_case after the ScalePNR process exits.
# Each completed admission has separate stage reports, cell counts and routing times.


def run_case(args):
    source = args.source.resolve()
    work = args.work.resolve()
    work.mkdir(parents=True, exist_ok=True)
    metrics_path = work / "metrics.json"
    metrics_path.unlink(missing_ok=True)
    spec = json.loads((source.parent / "manifest.json").read_text())[source.stem]
    two_clocks = source.parent.name == "2clk"
    tier = source.parent.parent if two_clocks else source.parent
    if spec["target"] != int(tier.name.removesuffix("k")) * 1000:
        raise ValueError("manifest target differs from size tier")
    if two_clocks and args.layout:
        timing = {"clocks": spec["clocks"], "max_delays": []}
        if set(timing["clocks"]) != {"clk_a", "clk_b"}:
            raise ValueError("two-clock spider design requires clk_a and clk_b")
    elif two_clocks:
        timing = json.loads(source.with_suffix(".json").read_text())
        if (timing != spec["constraints"] or len(timing["clocks"]) != 2 or
                constraint_tcl(timing) != source.with_suffix(".tcl").read_text()):
            raise ValueError("two-clock constraints differ from the placement workload")
    else:
        timing = {"clocks": {"clk": spec["period_ns"]}, "max_delays": []}

    started = time.monotonic()
    # Map memory, multiplication and shift registers into soft logic as in placement.
    if not (XRAY / "db/tilegrid.json").is_file():
        raise FileNotFoundError(f"prepare the Project X-Ray device database under {XRAY / 'db'}")
    (work / "synth.ys").write_text(
        f"read_verilog -sv {yosys_quote(source)}\n"
        "synth_xilinx -arch xc7 -flatten -top top -nobram -nolutram -nosrl "
        "-nodsp -nocarry -nowidelut\n"
        f"techmap -map {yosys_quote(XRAY / 'example_cells.v')}\n"
        "delete t:$scopeinfo\nclean\ncheck -assert\nwrite_json netlist.json\n")
    run_logged([args.yosys, "-T", "-s", "synth.ys"], work / "synthesis.log")
    design = json.loads((work / "netlist.json").read_text())
    cells = design["modules"]["top"]["cells"]
    mix = Counter(cell["type"] for cell in cells.values())
    registers = sum(n for kind, n in mix.items() if kind.startswith("FD"))
    if not registers or not any(kind.startswith("LUT") for kind in mix):
        raise ValueError(f"expected mapped LUTs and registers, got {mix}")
    with (XRAY / "db/package_pins.csv").open() as stream:
        constraints = clock_constraints(design, "top", timing["clocks"], list(csv.DictReader(stream)), args.layout)
    for line in constraint_tcl(timing).splitlines():
        if line.startswith("set_max_delay "):
            constraints += line + "\n"
    (work / "constraints.tcl").write_text(constraints)
    loads, expected_sinks = mapped_clock_sinks(design["modules"]["top"], timing["clocks"])
    del design, cells
    env = os.environ.copy()
    for switch in ("SCALEPNR_PLACEMENT_DB", "SCALEPNR_PLACE_ONLY", "SCALEPNR_CLOCK_ONLY"):
        env.pop(switch, None)
    env.update(TCL_LIBRARY=str(TESTS.parent / "libs/tcl8.6.14/library"),
               SCALEPNR_TEST_TOP="top", SCALEPNR_TEST_JSON=str(work / "netlist.json"),
               SCALEPNR_TEST_CONSTRAINTS=str(work / "constraints.tcl"),
               SCALEPNR_QUIET_ROUTES="1", SCALEPNR_SKIP_WRITE_DESIGN="1",
               SCALEPNR_FAILURE_ARTIFACT_DIR=str(work),
               SCALEPNR_PNR_RUN_CELLS=env.get("SCALEPNR_PNR_RUN_CELLS", "1000"))
    log = work / "routing.log.gz"
    routed = time.monotonic()
    run_logged([args.scalepnr, str(XRAY / "test.tcl")], log, env)
    input_cells = sum(n for kind, n in mix.items() if kind not in ("VCC", "GND"))
    runs, sinks = routing_results(log, loads, expected_sinks, input_cells)
    metrics = dict(source=source.name, sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
                   generic_target=spec["target"], device_cells=dict(sorted(mix.items())),
                   constraints=timing, registers_by_clock=loads, routed_clock_sinks=sinks,
                   runs=runs, pnr_seconds=time.monotonic()-routed,
                   synthesis_seconds=routed-started)
    if "cells" in spec:
        metrics["generic_cells"] = spec["cells"]
    if args.layout:
        metrics["io_layout"] = args.layout
    # The routing log is already compressed. Archive the other artifacts.
    for artifact in [work / "netlist.json", work / "synthesis.log",
                     *work.glob("routing_*.txt")]:
        with artifact.open("rb") as src, gzip.open(f"{artifact}.gz", "wb", compresslevel=1) as dst:
            shutil.copyfileobj(src, dst)
        artifact.unlink()
    metrics_path.write_text(json.dumps(metrics, indent=2) + "\n")
    print(f"{source.name}: {input_cells} cells, {len(runs)} runs, {sinks} clock sinks ({log})")
# Run the real design through Yosys and incremental ScalePNR and check routing completion.
# Called by the CTest command-line entry point.


def run_logged(command, log, env=None):
    compressed = log.suffix == ".gz"
    capture = gzip.open(log, "wb", compresslevel=1) if compressed else log.open("wb")
    with capture as stream, subprocess.Popen(
            command, cwd=log.parent, env=env, stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT) as process:
        next_flush = time.monotonic() + 1.0
        try:
            while data := process.stdout.read1(65536):
                stream.write(data)
                now = time.monotonic()
                if now >= next_flush:
                    stream.flush()
                    next_flush = now + 1.0
        except OSError:
            process.terminate()
            raise
        returncode = process.wait()
    if returncode:
        opener = gzip.open if compressed else open
        with opener(log, "rt", errors="replace") as stream:
            tail = "".join(deque(stream, maxlen=16))
        raise RuntimeError(f"{command[0]} exited {returncode}. See {log}\n{tail}")
# Keep tool output in the case directory and surface the last diagnostic on failure.
# Called by run_case for synthesis and routing.
# Stream in bounded chunks so verbose routing output never needs a plaintext copy.


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--layout", choices=("tight", "bangle", "split", "shared", "random"))
    parser.add_argument("--work", type=Path, required=True)
    parser.add_argument("--yosys", required=True)
    parser.add_argument("--scalepnr", required=True)
    run_case(parser.parse_args())
