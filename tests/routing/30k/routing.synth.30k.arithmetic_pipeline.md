# routing.synth.30k.arithmetic_pipeline

## Workload

[arithmetic_pipeline.sv](../../placing/30k/arithmetic_pipeline.sv) supplies the 30k design.
Registered sums feed rotate and XOR stages.
A missing carry-dependent data connection interrupts a downstream register cone.
The placement calibration measured 29,962 LUT4 and register cells.
The routing run applies `clk` at 5 ns.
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
ctest --test-dir build -R '^routing\.synth\.30k\.arithmetic_pipeline$' --output-on-failure
```

## History

Introduced for the 30k single-clock routing tier.
Run ten stopped after destination relocation exhausted placements for `stream[245][8]`.
Placed Fanout recovery used the retained DST at `(15,143)` and let the replay advance to run eleven.
