# routing.synth.5k.crossbar_switch

## Workload

[crossbar_switch.sv](../../placing/5k/crossbar_switch.sv) supplies the 5k design.
Four-way permutation stages share selection signals across several data lanes.
One select driver must reach every selected lane through its trunk and branches.
The placement calibration measured 5,120 LUT4 and register cells.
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
ctest --test-dir build -R '^routing\.synth\.5k\.crossbar_switch$' --output-on-failure
```

## History

Introduced for the 5k single-clock routing tier.
A run-four Repair gap had five free reverse arrivals leading to its retained end.
The nearby GAP regression now checks that Repair skips free arrivals outside that closed component.
Replaying the same gap reduced its forward search from 61,039 labels to three.
