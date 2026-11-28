# routing.synth.100k.2clk.crossbar_switch

## Workload

[crossbar_switch.sv](../../../placing/100k/2clk/crossbar_switch.sv) supplies the 100k design.
Four-way permutation stages share selection signals across several data lanes.
One select driver must reach every selected lane through its trunk and branches.
The placement calibration measured 99,840 LUT4 and register cells.
The routing run applies `clk_a` at 6 ns, `clk_b` at 9 ns.
Both independent streams contribute mapped register sinks.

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
ctest --test-dir build -R '^routing\.synth\.100k\.2clk\.crossbar_switch$' --output-on-failure
```

## History

Introduced for the 100k two-clock routing tier.
