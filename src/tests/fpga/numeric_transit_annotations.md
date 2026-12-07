# numeric_transit_annotations

Check that Moving can follow numeric Crossbar masks without textual connection records.

Fixture

- Place a register driver at `(7,0)` and its sink at `(0,0)`.
- Wire three physical jumps through `(10,2)` and `(8,2)`.
- Keep both transit Tiles outside the sink’s five-Tile direction switch.
- Keep the first jump within the fixed endpoint overshoot bound.
- Give the nodes names for diagnostics.
- Leave textual connection records absent.
- Give the sink a numeric terminal arc from the final DST to its input LOCAL.
- In the negative control, clear the first transit’s DST-to-SRC bit.
- Preserve the names and resolved jumps in that control.

Checks

- Run the routing stage’s standard task entry with the endpoints prepared.
- Expect success when the complete numeric path exists.
- Expect failure when the exact transit arc is absent.
- Require the positive binding to be complete and contain three jumps.
- Require the negative binding to report zero completed jumps.
- Audit route ownership and physical leases in both cases.

History

- Added coverage for numeric connectivity independent of printable annotations.
- Shortened the first detour to keep both controls within fixed trace bounds.
