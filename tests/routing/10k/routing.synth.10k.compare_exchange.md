# routing.synth.10k.compare_exchange

## Workload

[compare_exchange.sv](../../placing/10k/compare_exchange.sv) supplies the 10k design.
A compare result controls the outputs of each exchange section.
The RTL takes the low byte directly and delays the high byte by one cycle.
The calibration measured 9,995 LUT4 and register cells and applies `clk` at 6 ns.
The Artix-7 run mapped 9,448 cells, including 6,776 single-clock registers.
A completed comparator trunk can leave an open select branch at a later sink.

## Routing checks

Yosys checks the flattened design and the runner assigns every package pin.
Clock and Const must finish before Basic and Moving Trunks establish trunks.
Fanouts and Moving Destinations finish the branches in each placement chunk.
The runner checks full cell admission, clock coverage and route completion.
The 6 ns constraint guides placement. The check gates physical connectivity.
Setup and hold closure would require separate acceptance checks.
Record per-stage time and open work when a connection times out.

## Reproduction

```sh
ctest --test-dir build -R '^routing\.synth\.10k\.compare_exchange$' --output-on-failure
```

## History

On `39c6b5cd` at `-O2`, two runs sealed 6,923 cells before timing out in chunk 8.
