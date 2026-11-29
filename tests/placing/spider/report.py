#!/usr/bin/env python3
"""Print a CSV comparison of the spider placement matrix."""

import argparse
import csv
import json
from pathlib import Path
import sys

from benchmark import DUAL_LAYOUTS, LAYOUTS, validate_placement
from generate import TIERS


def rows(root, sizes, two_clocks):
    for size in sizes:
        directory = Path(size) / "2clk" if two_clocks else Path(size)
        manifest = json.loads((Path(__file__).resolve().parent / directory / "manifest.json").read_text())
        for design in ("mesh", "wide_pipeline"):
            work = root / directory / design
            clocks = manifest[design]["clocks"] if two_clocks else {"clk": manifest[design]["period_ns"]}
            synthesis = json.loads((work / "synthesis.json").read_text())
            for layout in DUAL_LAYOUTS if two_clocks else LAYOUTS:
                path = work / layout / "metrics.json"
                result = json.loads(path.read_text())
                if not result["passed"] or result["io"]["layout"] != layout:
                    raise RuntimeError(f"Invalid placement result in {path}")
                if result["constraints"]["clocks"] != clocks:
                    raise RuntimeError(f"Clock periods in {path} differ from the current manifest")
                validate_placement(result, synthesis, layout, result["io"]["seed"])
                projected = result["stages"][0]
                if projected["stage"] != "outline":
                    raise RuntimeError(f"Missing Outline metrics in {path}")
                row = dict(size=size, design=design, layout=layout,
                           seed=result["io"]["seed"], cells=synthesis["cells"],
                           chunks=result["runs"], device_side=result["device_side"],
                           outline_wns_ns=projected["wns_ns"], outline_tns_ns=projected["tns_ns"],
                           placed_wns_ns=result["final_wns_ns"], placed_tns_ns=result["final_tns_ns"])
                if two_clocks:
                    for clock, final in result["clocks"].items():
                        row[f"{clock}_period_ns"] = final["period_ns"]
                        for phase, timing in (("outline", projected["clocks"][clock]), ("placed", final)):
                            row[f"{phase}_{clock}_wns_ns"] = timing["wns_ns"]
                            row[f"{phase}_{clock}_tns_ns"] = timing["tns_ns"]
                            row[f"{phase}_{clock}_worst_path_ns"] = final["period_ns"] - timing["wns_ns"]
                    for stage in ("sorting", "swapping"):
                        row[f"accepted_{stage}_moves"] = sum(
                            int(event["accepted"])
                            for event in result["diagnostics"][f"PLACE_{stage.upper()}_SUMMARY"])
                else:
                    period = result["period_ns"]
                    row.update(period_ns=period, outline_worst_path_ns=period - projected["wns_ns"],
                               placed_worst_path_ns=period - result["final_wns_ns"])
                for stage in ("outline", "placed"):
                    spatial = result["spatial"][stage]
                    row[f"{stage}_occupied_tiles"] = spatial["occupied_tiles"]
                    row[f"{stage}_variance_x"] = spatial["variance_x"]
                    row[f"{stage}_variance_y"] = spatial["variance_y"]
                    row[f"{stage}_core_wire_p95_tiles"] = spatial["core_wire"]["p95_tiles"]
                    row[f"{stage}_io_wire_p95_tiles"] = spatial["io_wire"]["p95_tiles"]
                    if two_clocks:
                        grids = spatial["clock_register_density"]
                        row[f"{stage}_tiles_with_both_clocks"] = sum(
                            bool(a and b) for a, b in zip(grids["clk_a"], grids["clk_b"]))
                        for clock, grid in grids.items():
                            row[f"{stage}_{clock}_register_tiles"] = sum(bool(count) for count in grid)
                            row[f"{stage}_{clock}_io_wire_p95_tiles"] = spatial["clock_io_wire"][clock]["p95_tiles"]
                yield row
# Reads the final and projected timing and geometry for each requested test.
# Called by main() to validate cases before writing the CSV.
# Each layout has its own measured result and shares its design's synthesis count.


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path, required=True)
    parser.add_argument("--sizes", nargs="+", choices=TIERS, default=list(TIERS))
    parser.add_argument("--two-clocks", action="store_true")
    args = parser.parse_args()
    report = list(rows(args.build / "tests/placing/spider", args.sizes, args.two_clocks))
    writer = csv.DictWriter(sys.stdout, fieldnames=report[0].keys(), lineterminator="\n")
    writer.writeheader()
    writer.writerows(report)
# Prints the selected size tiers as CSV.
# Called from the command line.


if __name__ == "__main__":
    main()
