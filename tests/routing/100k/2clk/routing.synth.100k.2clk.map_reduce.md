# routing.synth.100k.2clk.map_reduce

## Workload

[map_reduce.sv](../../../placing/100k/2clk/map_reduce.sv) supplies the 100k design.
Parallel products feed a registered reduction tree.
Map distribution stresses Fanouts while the reduction stages concentrate sink inputs.
The placement calibration measured 99,949 LUT4 and register cells.
The routing run applies `clk_a` at 8 ns, `clk_b` at 12 ns.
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
ctest --test-dir build -R '^routing\.synth\.100k\.2clk\.map_reduce$' --output-on-failure
```

## History

Introduced for the 100k two-clock routing tier.
