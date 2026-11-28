# routing.synth.80k.crossbar_switch

## Workload

[crossbar_switch.sv](../../placing/80k/crossbar_switch.sv) supplies the 80k design.
Four-way permutation stages share selection signals across several data lanes.
One select driver must reach every selected lane through its trunk and branches.
The placement calibration measured 80,000 LUT4 and register cells.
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
ctest --test-dir build -R '^routing\.synth\.80k\.crossbar_switch$' --output-on-failure
```

## History

Introduced for the 80k single-clock routing tier.
