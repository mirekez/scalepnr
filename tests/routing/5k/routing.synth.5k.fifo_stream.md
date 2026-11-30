# routing.synth.5k.fifo_stream

## Workload

[fifo_stream.sv](../../placing/5k/fifo_stream.sv) supplies the 5k design.
Read and write pointers control circular storage and local enables.
A routed data output can coexist with an open enable or pointer-feedback input.
The placement calibration measured 4,917 LUT4 and register cells.
The routing run applies `clk` at 8 ns.
The mapped registers belong to one primary clock domain.

## Routing checks

Yosys checks the flattened design before routing.
The device run assigns package pins to every input and output bit.
Clock routing must complete before the protected trees carry register clocks.
Const routing connects constant loads from local constant resources.
Basic establishes ordinary trunks and Moving Trunks handles remaining drivers.
Fanouts and Moving destinations must finish the remaining branches.
Incremental PnR checks the admitted physical connections after routing.

## Reproduction

```sh
ctest --test-dir build -R '^routing\.synth\.5k\.fifo_stream$' --output-on-failure
```

## History

Introduced for the 5k single-clock routing tier.
A released `slice$7308.CE` trunk exhausted its options while Moving was focused
on an unrelated cell. Regression `5.8_repair_defers_external_moving_restart`
covers deferral. The physical replay routed the CE after the focus ended.
The recursive `slice$6567.D` input mapped to `BYP6` at both tried placements.
Each compact Grounding had a busy incoming SRC. Regression
`8.13_moving_uses_ingress_freed_by_grounding` covers cutting the same transit
owner at the SRC and DST of that jump and repairing the displaced binding.
The scoped replay connected the input through `(16,92)/SRC21` and
`(16,93)/DST21`. The displaced binding returned to ordinary routing.
The displaced `o127/I4` Fanout then spent the retained trace allowance while
its sink was held by an enclosing repair. Its mapped driver had a free
multi-jump path. Regression `7.33_moving_traces_driver_to_held_sink` checks
that the driver can trace to the held Grounding after this limit.
