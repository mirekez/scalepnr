# Synthesized routing acceptance

The 195 long CTest cases cover seven placement size tiers. Per-fix regressions live in
`src/tests`. Run these workloads separately, starting with the smallest tier. The original 147 use
the single-clock and two-clock design manifests.
Each case reads the original SystemVerilog and clock requirements from
`tests/placing/<size>[/2clk]`. The matching directories here contain the case
descriptions. The size is the placement manifest's generic LUT4-plus-register
count. The router uses the actual LUT1–LUT6 and flip-flop counts from Artix-7
synthesis. Both counts appear in the results for the original 147 cases.

The 48 spider cases read the mesh and wide pipeline from `tests/placing/spider`
at 5k, 10k, 50k and 100k. The XC7A100T package has two bonded IOB columns.
The tight layout assigns inputs and clock to the west and outputs to the east.
Bangle uses the west column for all 193 ports. Random uses seed 314159
to assign distinct pins from both columns, including an MRCC for the clock.
The two-clock spider designs pin each independently clocked 48-bit domain to its
own column in the split layout, share the west column in the shared layout, and
use both columns in the random layout. Split and shared reserve the ends of both
columns. Their clock periods come from each tier’s manifest. Spider artifacts
live in `spider/<size>[/2clk]/<family>/<layout>/` under the routing build tree.

## Running a case

Prepare the repository's Project X-Ray xc7a100tfgg676-1 device database in
`tests/prjxray/db`, and activate the project's compiler and Yosys environment.
The database setup is described in [the device examples](../prjxray/README.examples.md).
Routing uses ScalePNR directly and requires neither Vivado nor a bitstream exporter.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DSCALEPNR_SYNTH_ROUTING_TESTS=ON
cmake --build build --target scalepnr -j4
ctest --test-dir build -R '^routing\.synth\.1k\.arithmetic_pipeline$' --output-on-failure
```

For the full suite, finish each tier before starting the next. A failed case
stops this sequence and keeps its diagnostics in the case directory.

```sh
for size in 1k 5k 10k 30k 50k 80k 100k; do
    ctest --test-dir build --stop-on-failure --output-on-failure \
        -R "^routing\.synth\.${size}\." || exit 1
done
```

## What passes

Yosys checks the flattened design and maps soft arithmetic and memory to logic.
Each declared clock gets a distinct clock-capable package pin. Data ports get
distinct I/O pins. The asynchronous FIFO also applies its two directional
maximum delays. The existing device Tcl flow runs incremental `pnr_design`.
ScalePNR audits admitted physical connections as each run finishes.

For every admission the driver checks the Clock and Const stages, the Moving Trunks
barrier, and completion of the remaining Fanouts through Moving destinations. It
traces mapped register clock pins to their primary inputs and checks clock sink
coverage and final admitted cell counts. Successful
placement alone cannot produce passing metrics. The applied timing constraints
guide placement. This suite measures physical routing completion.

Each run writes `synth.ys`, `synthesis.log`, `netlist.json`, `constraints.tcl`,
and `routing.log.gz` under `build/tests/routing/<size>[/2clk]/<family>/`.
The runner compresses the routing log as the tool writes it.
Successful runs write `metrics.json` with the mapped cell mix, clock loads, and
per-admission routing times, stage durations, and task counts. They also gzip the
netlist, synthesis log, and text diagnostics.
A failed run retains the other artifacts in their original form. Read the failed
stage and net from `routing.log.gz` before rerunning a case. CTest serializes this
suite's device runs because each process loads the full device database.
