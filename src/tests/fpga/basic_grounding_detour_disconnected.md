# basic_grounding_detour_disconnected

Verify that Grounding fails when the required terminal arc is absent.
The request connects (41,8)/LOCAL146 to (37,36)/LOCAL83.
Use the captured numeric frontier and a registered transit owner.
The positive companion has an eligible Grounding approach through that owner.

## Required checks

Remove the arc from JOINT9 to LOCAL83 at the sink Tile.
Invalidate derived Crossbar masks to reflect the missing arc.
Confirm that there is no free source-to-input route.
Immediate cancellation must leave both bindings and foreign owners intact.
Run the Grounding attempt with 65,536 labels and the 200-hop limit.
Let the callback consider registered transit that could legally be cut.
Require failure and zero applied cuts.
The requester must still have no route binding or stored fragments.
The foreign transit must still have its complete route.
Audit and match the live leases to the actual registered owners.

## Scope

The test checks missing terminal connectivity in the presence of a cut policy.
The protected companion keeps the terminal arc and protects its owner.
All fixture identities and connectivity are numeric and abstract.
The disconnected case keeps the captured driver and sink placements.

## History

Retained the disconnected control with its original search limits.
