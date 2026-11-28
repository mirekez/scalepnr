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

## Two clocks

The `2clk/` directory in each tier pairs two independent 48-bit domains.
Each mesh domain is its own registered grid. Each pipeline domain has the
same stage count as the single-clock workload. The size target applies to
the pair. Each clock has its own period in the manifest, and the three
layouts share both periods and the synthesized netlist.

| Tier | Mesh periods A / B (ns) | Pipeline periods A / B (ns) |
| --- | --- | --- |
| 5k | 0.88 / 1.10 | 0.85 / 1.01 |
| 10k | 1.22 / 1.51 | 1.15 / 1.64 |
| 50k | 3.05 / 3.57 | 2.85 / 3.52 |
| 100k | 4.52 / 5.44 | 3.70 / 4.92 |

The periods were set roughly 0.13 ns below each domain's longest estimated
path across the three reference layouts. That puts the hardest layouts past
the placer's 0.10 ns setup repair threshold in the reference placement.

| Layout | Fixed pins for each clock and its two data buses |
| --- | --- |
| `split` | `clk_a` and its buses use the west edge, `clk_b` and its buses use the east edge |
| `shared` | Both domains use distinct slots on the west edge |
| `random` | Both domains draw from the same seeded pool of unique perimeter slots |

The split and shared tests use edge sites between the corners. The synthesis
fixture traces each output bus back to its own inputs and checks the clock net
of every mapped register. Placement checks the audited endpoint counts for
both clocks at every measured stage and checks both clocks' final setup slack.
The reports include register density and I/O wire lengths per clock, with
per-clock WNS and TNS from Outline through the end of placement. WNS is
signed slack in ns. TNS is the sum of setup deficits in ns, so it is
positive when endpoints miss their clock period.

```sh
ctest --test-dir build-release -j4 -R '^placing\.spider\.[^.]+\.2clk\.' --output-on-failure
python3 tests/placing/spider/report.py --build build-release --two-clocks
```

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

Use `-R '^placing\.spider\.5k\.(mesh|wide_pipeline)\.'` for the six
single-clock placements in the smallest tier. CTest
automatically includes their Yosys and design synthesis fixtures. For each
case, `build-release/tests/placing/spider/<size>/<design>/<layout>/` holds the
pin constraints, run log and `metrics.json`. Two-clock cases use an additional
`2clk/` directory between the size and design. Each design directory holds the
shared netlist and synthesis log. The CSV includes the clock period and
estimated worst path delay for both phases. `report.py --sizes 5k 10k` prints
only those tiers. Run `python3 tests/placing/spider/generate.py` to regenerate the
RTL and manifests, or pass the tier names to regenerate only those tiers.
