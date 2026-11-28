#!/usr/bin/env python3
"""Print a CSV comparison of the spider placement matrix."""

import argparse
import csv
import json
from pathlib import Path
import sys

from benchmark import LAYOUTS, validate_placement
from generate import TIERS


def rows(root, sizes):
    for size in sizes:
        for design in ("mesh", "wide_pipeline"):
            work = root / size / design
            synthesis = json.loads((work / "synthesis.json").read_text())
            for layout in LAYOUTS:
                path = work / layout / "metrics.json"
                result = json.loads(path.read_text())
                if not result["passed"] or result["io"]["layout"] != layout:
                    raise RuntimeError(f"Invalid placement result in {path}")
                validate_placement(result, synthesis, layout, result["io"]["seed"])
                projected = result["stages"][0]
                if projected["stage"] != "outline":
                    raise RuntimeError(f"Missing Outline metrics in {path}")
                period = result["period_ns"]
                row = dict(size=size, design=design, layout=layout,
                           seed=result["io"]["seed"], cells=synthesis["cells"],
                           chunks=result["runs"], device_side=result["device_side"], period_ns=period,
                           outline_wns_ns=projected["wns_ns"], outline_tns_ns=projected["tns_ns"],
                           placed_wns_ns=result["final_wns_ns"], placed_tns_ns=result["final_tns_ns"],
                           outline_worst_path_ns=period - projected["wns_ns"],
                           placed_worst_path_ns=period - result["final_wns_ns"])
                for stage in ("outline", "placed"):
                    spatial = result["spatial"][stage]
                    row[f"{stage}_occupied_tiles"] = spatial["occupied_tiles"]
                    row[f"{stage}_variance_x"] = spatial["variance_x"]
                    row[f"{stage}_variance_y"] = spatial["variance_y"]
                    row[f"{stage}_core_wire_p95_tiles"] = spatial["core_wire"]["p95_tiles"]
                    row[f"{stage}_io_wire_p95_tiles"] = spatial["io_wire"]["p95_tiles"]
                yield row
# Reads the final and projected timing and geometry for each requested test.
# Called by main() to validate cases before writing the CSV.
# Each layout has its own measured result and shares its design's synthesis count.


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path, required=True)
    parser.add_argument("--sizes", nargs="+", choices=TIERS, default=list(TIERS))
    args = parser.parse_args()
    report = list(rows(args.build / "tests/placing/spider", args.sizes))
    writer = csv.DictWriter(sys.stdout, fieldnames=report[0].keys(), lineterminator="\n")
    writer.writeheader()
    writer.writerows(report)
# Prints the selected size tiers as CSV.
# Called from the command line.


if __name__ == "__main__":
    main()
