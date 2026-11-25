# cut_preview_work

Purpose. Verify that previewing a cut reports exact releases with bounded work.
Run with the fpga.cut_preview_work regression.

## Fixture

Seventeen sibling routes share a numeric routing tree.
One branch crosses the two contested resources.
The first affected Tile has an internal jump before its exit.
Both the authoritative registration and fallback lookup paths are exercised.

## Required checks

The preview selects the binding that uses both contested nodes.
It includes the whole affected visit, including the earlier internal jump.
The previous Tile retains its SRC.
A partial cut preserves the next Tile's existing arrival.
Previewing either form leaves the routing revision and all wires intact.

An unselected alias keeps the resources it still references.
Selecting both dependencies yields the same cut footprint.
The work checks count binding resolutions and fragment visits.
One released node must not trigger another scan of the same route.
An ownership audit verifies the fixture before and after both controls.

## History

Captured a repeated ownership lookup in cut preview.
Updated the footprint for whole-CB cuts.
