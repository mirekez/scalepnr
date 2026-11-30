# routing.synth.5k.compare_exchange

## Workload

[compare_exchange.sv](../../placing/5k/compare_exchange.sv) supplies the 5k design.
A compare result controls the outputs of each exchange section.
A completed comparator trunk can still leave a select branch at a later sink open.
The placement calibration measured 4,946 LUT4 and register cells.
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
ctest --test-dir build -R '^routing\.synth\.5k\.compare_exchange$' --output-on-failure
```

## History

Introduced for the 5k single-clock routing tier.
Moving Trunks relocated `slice$5511` onto transit of its own detached input.
Regression `8.12_moving_cuts_transit_of_detached_input` covers the cut.
The physical replay completed the formerly rejected Takeoff.
