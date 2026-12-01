# fpga.packing

This suite exercises cell placement and cluster packing on synthetic Tiles
with numeric Crossbar nodes. It checks that cells can use the available
resource slots and that dedicated connections and external inputs keep the
resources they need.

## Mandatory input JOINTs

The fixture connects two independently driven inputs to LOCAL90 and LOCAL91.
Both input LOCALs can be reached from DST10 and DST11 through JOINT15.
Strict packing accepts one input and rejects the other when both require
that JOINT. Relaxed initial placement can defer the conflict to routing.

In the bypass variant, DST12 reaches LOCAL90 through JOINT16, LOCAL92 and
JOINT17. If DST12 has a physical incoming jump, the first input does not
reserve JOINT15 and strict packing accepts both inputs in separate slots.
The second input still reserves JOINT15 because its LOCAL has no bypass.
Queries for the same packed input return the same reservation on repeat.

In the disconnected variant the bypass is wired internally but DST12 has
no physical incoming jump. JOINT15 stays reserved and strict packing must
reject the second input.

The variant covers a mismatch found while investigating a 50K Moving Trunks
failure. Packing considered paths with at most two JOINTs and no intervening
LOCALs. Grounding can also follow longer directed Crossbar paths.

Run with `ctest -R '^fpga\.packing$' --output-on-failure`.
