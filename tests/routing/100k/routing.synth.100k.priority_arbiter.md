# routing.synth.100k.priority_arbiter

## Workload

[priority_arbiter.sv](../../placing/100k/priority_arbiter.sv) supplies the 100k design.
Priority and rotating eligibility determine the next grant.
A shared mask bit can route to one grant input while another branch remains open.
The placement calibration measured 99,964 LUT4 and register cells.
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
ctest --test-dir build -R '^routing\.synth\.100k\.priority_arbiter$' --output-on-failure
```

## History

Introduced for the 100k single-clock routing tier.
