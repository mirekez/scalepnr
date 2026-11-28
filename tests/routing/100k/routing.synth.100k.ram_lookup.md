# routing.synth.100k.ram_lookup

## Workload

[ram_lookup.sv](../../placing/100k/ram_lookup.sv) supplies the 100k design.
Synchronous banks decode addresses and implement read-modify-write in soft logic.
A decoder output may need multiple branches before every stored bit is reachable.
The placement calibration measured 99,863 LUT4 and register cells.
The routing run applies `clk` at 10 ns.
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
ctest --test-dir build -R '^routing\.synth\.100k\.ram_lookup$' --output-on-failure
```

## History

Introduced for the 100k single-clock routing tier.
