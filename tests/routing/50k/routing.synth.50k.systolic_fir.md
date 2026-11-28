# routing.synth.50k.systolic_fir

## Workload

[systolic_fir.sv](../../placing/50k/systolic_fir.sv) supplies the 50k design.
Delayed samples and pipeline sums connect adjacent FIR sections.
The sum path and the delayed sample stream must both reach the next section.
The placement calibration measured 49,947 LUT4 and register cells.
The routing run applies `clk` at 6 ns.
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
ctest --test-dir build -R '^routing\.synth\.50k\.systolic_fir$' --output-on-failure
```

## History

Introduced for the 50k single-clock routing tier.
