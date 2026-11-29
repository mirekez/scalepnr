# routing.synth.1k.compare_exchange

## Workload

[compare_exchange.sv](../../placing/1k/compare_exchange.sv) supplies the 1k design.
A compare result controls the outputs of each exchange section.
A completed comparator trunk can still leave a select branch at a later sink open.
The placement calibration measured 992 LUT4 and register cells.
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
ctest --test-dir build -R '^routing\.synth\.1k\.compare_exchange$' --output-on-failure
```

## History
Exposed premature Fanout relocation and a disconnected island shared by two LUT inputs. Regression 6.3 exercises their shared Repair.
Later exposed a Takeoff cut that became ineligible at a packed destination. Regression 7.18 checks that Moving tries the next eligible Takeoff.
