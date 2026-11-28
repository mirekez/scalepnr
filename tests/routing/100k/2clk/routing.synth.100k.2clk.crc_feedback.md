# routing.synth.100k.2clk.crc_feedback

## Workload

[crc_feedback.sv](../../../placing/100k/2clk/crc_feedback.sv) supplies the 100k design.
The CRC state drives both polynomial feedback and the next streamed byte.
Look for a missing feedback branch even when the forward stream has a trunk.
The placement calibration measured 99,970 LUT4 and register cells.
The routing run applies `clk_a` at 5 ns, `clk_b` at 7.5 ns.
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
ctest --test-dir build -R '^routing\.synth\.100k\.2clk\.crc_feedback$' --output-on-failure
```

## History

Introduced for the 100k two-clock routing tier.
