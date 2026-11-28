# Spider placement workloads

Each size tier contains a registered mesh and a 96-bit wide pipeline. CTest
synthesizes each design once, then uses that exact mapped netlist and device
for the three I/O layouts. Cell counts are measured after Yosys `abc -lut 4`
and must be within 10% of the tier. The mesh runs at 6 ns and the pipeline
at 5 ns across all four sizes.

| Tier | Mesh dimensions | Pipeline stages |
| --- | ---: | ---: |
| `5k` | 12 × 13 | 26 |
| `10k` | 17 × 18 | 52 |
| `50k` | 39 × 40 | 260 |
| `100k` | 55 × 57 | 521 |

## I/O constraints

| Layout | Fixed pins |
| --- | --- |
| `tight` | Inputs on the west edge, outputs on the east edge |
| `bangle` | Inputs and outputs on the west edge, using distinct slots |
| `random` | Inputs and outputs drawn without replacement from all perimeter slots using seed `314159` |

Both designs have 96 data inputs, 96 data outputs and one clock input. The
clock follows the input pin rule. Every test audits the exact coordinates and
slots of all 193 pins. The fixtures use the generic square device described
in [the placement suite](../README.md). All three layouts use the same resource
budget. `benchmark.py --layout random --seed N` accepts another unsigned
32-bit seed for a repeat run from a completed synthesis fixture.

## What the tests measure

The full netlist goes through coarse spreading and physical tile capacity
legalization in Outline. Packing, Sorting, Swapping and any post-swap Sorting
then run for every chunk. The fixture checks legal resource occupancy, pin
positions, completed chunks and timing endpoints throughout the flow.

Outline and final placement record per-tile cell and register density,
occupied tile counts, peak tile demand, normalized coordinate variance and
the largest quadrant's share of cells. Each phase records mean and 95th
percentile Manhattan length for core data connections and package data
connections. Those distances reveal different tradeoffs for each pin layout.
For example, a bangle design can keep more I/O connections short by using
more tiles near the west edge. A single spread target would miss that tradeoff.

Outline WNS and TNS use projected tile coordinates. The stage log records the
estimated setup slack and endpoint coverage for every chunk. Final WNS must
be at least −0.10 ns, with all endpoints evaluated at their actual placed
coordinates. These are pre-route setup timing estimates.

## Run and compare

```sh
cmake -S . -B build-release -DCMAKE_BUILD_TYPE=Release
cmake --build build-release --target placing_synth_test -j2
ctest --test-dir build-release -j4 -R '^placing\.spider\.' --output-on-failure
python3 tests/placing/spider/report.py --build build-release
```

Use `-R '^placing\.spider\.5k\.'` for the first six placement cases. CTest
automatically includes their Yosys and design synthesis fixtures. For each
case, `build-release/tests/placing/spider/<size>/<design>/<layout>/` holds the
pin constraints, run log and `metrics.json`. Each design directory holds the
shared netlist and synthesis log. The CSV includes the clock period and
estimated worst path delay for both phases. `report.py --sizes 5k 10k` prints
only those tiers. Run `python3 tests/placing/spider/generate.py` to regenerate the
RTL and manifests, or pass the tier names to regenerate only those tiers.
