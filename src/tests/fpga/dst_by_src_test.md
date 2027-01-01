# dst_by_src_test

Verify numeric jump lookups after the device loader builds Crossbar types.
Only other Crossbars can provide jump anchors.

## Fixture

Use standalone synthetic Crossbars with typed numeric entries.
Include a fixed wire whose first usable anchor is beyond a passive segment.
Include an input LOCAL and an internal wire tagged with SRC and DST roles.
Keep a pair of unrelated roles that share a numeric ID.

## Checks

Resolve the first switchable inter-Tile destination.
Preserve a resolved anchor even when its offset exceeds the nominal lane.
For all 225 headings, visitAllSourcesByAngle() must visit the sole SRC once.
The scalar and enumerated jump lookups reject raw intra-Crossbar entries.
The anchor cursor rejects the same entries.
Compare populated forward rows with raw resolution for two views of one CB.
Check exact offsets, first wire, callback order, cancellation and repeat loading.
After population, the internal wire appears as a JOINT with its original PIPs.
The incoming mask contains only resolved jump anchors.
Directional lookup uses the same inter-Tile rule.

## Running

Build `dst_by_src_test` and run `ctest -R '^fpga.dst_by_src$'`.

## History

Extended to cover internal JOINT conversion and reject intra-Crossbar jumps.
