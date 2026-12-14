#!/usr/bin/env python3
"""Route the saved Map Reduce netlist or reproduce its historical driver move."""

import argparse
import difflib
import gzip
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys


FIXTURE = Path(__file__).resolve().with_suffix("")
sys.path.insert(0, str(FIXTURE.parents[1]))
from run import mapped_clock_sinks, routing_results

XRAY = FIXTURE.parents[2] / "prjxray"
NET = "$abc$16290$lut$aiger16289$2437.$techmap16343$abc$16290$lut$aiger16289$2437.A[4]"
ATTEMPT = 4381
MIN_REPLACEMENT_STATES = 20_000


def read_window(snapshot):
    tiles = {}
    block = []
    coordinate = None
    with snapshot.open() as stream:
        header = stream.readline()
        for line in stream:
            if match := re.match(r"^TILE coord=\((\d+),(\d+)\)", line):
                x, y = map(int, match.groups())
                coordinate = (x, y) if 25 <= x <= 35 and 62 <= y <= 72 else None
                block = []
            if coordinate is not None:
                block.append(line)
                if line == "END_TILE\n":
                    if coordinate in tiles:
                        raise ValueError(f"duplicate tile {coordinate} in {snapshot}")
                    tiles[coordinate] = "".join(block)
                    coordinate = None
    if len(tiles) != 121:
        raise ValueError(f"expected all 121 tiles, captured {len(tiles)} in {snapshot}")
    return header + "".join(tiles[tile] for tile in sorted(tiles))
# Keep the inclusive tile window from a full pre-attempt dump.
# Used to save the fixture and compare a replay with the original pre-attempt state.
# Each tile has a separate placement and lease record that must stay together.


def run_replay(scalepnr, work, verify_historical_window):
    work.mkdir(parents=True, exist_ok=True)
    snapshot = work / "tiles.before.txt"
    cropped = work / "window.before.txt"
    report = work / "routing_failure.txt"
    log = work / "routing.log"
    for artifact in (snapshot, cropped, report):
        artifact.unlink(missing_ok=True)

    design = work / "netlist.json"
    with gzip.open(FIXTURE.with_suffix(".json.gz"), "rb") as source, design.open("wb") as target:
        shutil.copyfileobj(source, target)
    environment = {
        key: value for key, value in os.environ.items() if not key.startswith("SCALEPNR_")
    }
    environment.update(
        TCL_LIBRARY=str(XRAY.parents[1] / "libs/tcl8.6.14/library"),
        SCALEPNR_TEST_JSON=str(design),
        SCALEPNR_TEST_TOP="top",
        SCALEPNR_TEST_CONSTRAINTS=str(FIXTURE.with_suffix(".tcl")),
        SCALEPNR_FAILURE_ARTIFACT_DIR=str(work),
        SCALEPNR_PNR_RUN_CELLS="1000",
        SCALEPNR_QUIET_ROUTES="1",
        SCALEPNR_SKIP_WRITE_DESIGN="1",
    )
    if verify_historical_window:
        environment.update(
            SCALEPNR_DRIVER_MOVE_SNAPSHOT=str(snapshot),
            SCALEPNR_DRIVER_MOVE_SNAPSHOT_ATTEMPT=str(ATTEMPT),
        )
    with log.open("wb") as output:
        run = subprocess.run([scalepnr, XRAY / "test.tcl"], cwd=work, env=environment,
                             stdout=output, stderr=subprocess.STDOUT, check=False)

    if not verify_historical_window:
        if run.returncode != 0:
            raise ValueError(f"routing exited with status {run.returncode}. See {log}")
        module = json.loads(design.read_text())["modules"]["top"]
        cells = sum(cell["type"] not in ("VCC", "GND") for cell in module["cells"].values())
        loads, expected_sinks = mapped_clock_sinks(module, {"clk": 8})
        runs, sinks = routing_results(log, loads, expected_sinks, cells)
        print(f"Routed {cells} cells in {len(runs)} runs with {sinks} clock sinks. See {log}")
        return

    if not snapshot.is_file():
        raise ValueError(f"driverMoving attempt {ATTEMPT} did not produce a snapshot. See {log}")

    actual = read_window(snapshot)
    cropped.write_text(actual)
    expected = FIXTURE.with_suffix(".txt").read_text()
    if actual != expected:
        difference = list(difflib.unified_diff(expected.splitlines(), actual.splitlines(),
                                              fromfile="fixture", tofile="replay", n=1))
        raise ValueError(f"pre-attempt tiles changed. See {cropped}\n" + "\n".join(difference[:40]))
    if run.returncode == 0:
        print(f"Matched all 121 pre-attempt tiles and routed to completion. See {log}")
        return
    if run.returncode != 1:
        raise ValueError(f"unexpected ScalePNR exit status {run.returncode}. See {log}")

    failure = report.read_text() if report.is_file() else ""
    if 'reason=connection timeout after 1 second' not in failure:
        raise ValueError(f"unexpected routing failure. See {log}")
    if f"\nnet={NET}\n" not in failure:
        raise ValueError(f"timed out on a different net. See {report}")
    timed_out = next((line for line in failure.splitlines()
                      if f"ROUTE_CONNECTION_TIMEOUT_TASK attempt={ATTEMPT} " in line
                      and "operation='driverMoving'" in line), "")
    count = re.search(r"preemption_replacement_expanded=(\d+)", timed_out)
    if count is None or int(count[1]) < MIN_REPLACEMENT_STATES:
        raise ValueError(f"replacement search did not reach {MIN_REPLACEMENT_STATES} states. See {report}")
    cpu = re.search(r"process_cpu_ms=([\d.]+)", timed_out)
    print(f"Matched all 121 pre-attempt tiles and reproduced {count[1]} replacement states "
          f"({cpu[1] if cpu else 'unknown'} ms CPU). See {report}")
# Route the captured design and optionally verify the old driver's exact tile window and work.
# Called by the CTest replay.


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scalepnr", type=Path, required=True)
    parser.add_argument("--work", type=Path, required=True)
    parser.add_argument("--verify-historical-window", action="store_true",
                        help="reproduce attempt 4381 using the original snapshot-capable binary")
    args = parser.parse_args()
    run_replay(args.scalepnr.resolve(), args.work.resolve(), args.verify_historical_window)
