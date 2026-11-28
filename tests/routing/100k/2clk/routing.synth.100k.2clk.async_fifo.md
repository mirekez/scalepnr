# routing.synth.100k.2clk.async_fifo

## Workload

[async_fifo.sv](../../../placing/100k/2clk/async_fifo.sv) supplies the 100k design.
Gray pointers cross clock domains through two-stage synchronizers.
The write and read clock trees each have sinks, and crossed data still needs physical routing.
The placement calibration measured 99,762 LUT4 and register cells.
The routing run applies `clk_a` at 8 ns, `clk_b` at 12 ns.
The FIFO additionally applies 6 ns and 7 ns crossing limits.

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
ctest --test-dir build -R '^routing\.synth\.100k\.2clk\.async_fifo$' --output-on-failure
```

## History

Introduced for the 100k two-clock routing tier.
