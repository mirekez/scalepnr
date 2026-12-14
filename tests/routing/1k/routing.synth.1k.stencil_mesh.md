# routing.synth.1k.stencil_mesh

## Workload

[stencil_mesh.sv](../../placing/1k/stencil_mesh.sv) supplies the 1k design.
Each registered mesh update receives values from several neighbors.
Checking every receiving input exposes holes in a partially routed neighborhood.
The placement calibration measured 931 LUT4 and register cells.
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
ctest --test-dir build -R '^routing\.synth\.1k\.stencil_mesh$' --output-on-failure
```

## History

Introduced for the 1k single-clock tier. A Moving destinations timeout led to the regression for reconnecting a reserved input during a nested move.
