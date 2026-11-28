# Synthesized routing acceptance

The 147 CTest cases use the seven placement size tiers in ascending order.
Each case reads the original SystemVerilog and clock requirements from
`tests/placing/<size>[/2clk]`. The matching directories here contain the case
descriptions. The size is the placement manifest's generic LUT4-plus-register
count. The router uses the actual LUT1–LUT6 and flip-flop counts from Artix-7
synthesis. Both counts appear in the results.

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
and `routing.log` under `build/tests/routing/<size>[/2clk]/<family>/`.
Successful runs write `metrics.json` with the mapped cell mix, clock loads, and
per-admission routing times, stage durations, and task counts. They gzip the netlist,
logs and text diagnostics.
A failed run leaves these files uncompressed. Inspect the failed stage and its
net in `routing.log` before rerunning a case. CTest serializes this suite's
device runs because each process loads the full device database.
