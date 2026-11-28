# routing.synth.100k.2clk.stencil_mesh

## Workload

[stencil_mesh.sv](../../../placing/100k/2clk/stencil_mesh.sv) supplies the 100k design.
Each registered mesh update receives values from several neighbors.
Checking every receiving input exposes holes in a partially routed neighborhood.
The placement calibration measured 99,904 LUT4 and register cells.
The routing run applies `clk_a` at 6 ns, `clk_b` at 9 ns.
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
ctest --test-dir build -R '^routing\.synth\.100k\.2clk\.stencil_mesh$' --output-on-failure
```

## History

Introduced for the 100k two-clock routing tier.
