# basic_detour

Route the recorded detour through an internal LOCAL input bridge.
Keep the original numeric frontier and resolved SRC geometry.
Use abstract node names, fixed endpoints and registered foreign owners.
Missing captured exits terminate at real owned obstructions.
Inter-Tile obstruction routes occupy an opaque SRC and DST per Tile.
The captured same-Crossbar continuations use JOINTs.
Independent reachability checks whether the sink is connected.

## Search contract

The caller requests at most nineteen physical Tile transitions.
The accepted route must satisfy that same nineteen-hop bound.
The normal positive request allows 1,048,576 recursive labels.
The larger-budget positive control allows 2,097,152 recursive labels.
The disconnected negative control retains its 32768-label cap.
Angle priority determines the order; these bounds do not reorder choices.
The blocked variant disconnects the final input continuation.

## State and ownership

Immediate cancellation must not install a route or alter foreign owners.
Success must install exactly one complete source-to-input binding.
The required internal LOCAL bridge must remain in the accepted path.
The source and sink must retain their fixed placements.
Audit all installed leases and registered route ownership.
Unrouting must release the requester without damaging other owners.

## History

Aligned the label budget and test timeout with the nineteen-hop witness.
