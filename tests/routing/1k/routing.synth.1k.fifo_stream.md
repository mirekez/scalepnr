# routing.synth.1k.fifo_stream

## Workload

[fifo_stream.sv](../../placing/1k/fifo_stream.sv) supplies the 1k design.
Read and write pointers control circular storage and local enables.
A routed data output can coexist with an open enable or pointer-feedback input.
The placement calibration measured 1,097 LUT4 and register cells.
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
ctest --test-dir build -R '^routing\.synth\.1k\.fifo_stream$' --output-on-failure
```

## History

Added for the 1k tier. Its detached-tail deadline led to [regression 5.6](../../../src/tests/routing/5.6_source_repair_aims_past_detached_tail.md).
